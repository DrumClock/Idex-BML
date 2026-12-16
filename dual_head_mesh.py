# Bed mesh compensation for a second print head with its own Z axis
#
# The first (reference) head is compensated by [bed_mesh] as usual.
# The second head has its own Z stepper, registered as an extra G-code
# axis (e.g. U) via MANUAL_STEPPER ... GCODE_AXIS=U.  This module keeps
# that axis following
#
#     dZ = Mesh(X2, Y2) - Mesh(X1, Y1)
#
# so that both nozzles keep the same distance from the bed.
#
# Install: copy to klipper/klippy/extras/dual_head_mesh.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, math

ACTIVE_DC_MODES = ('COPY', 'MIRROR')

class DualHeadMesh:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.axis_id = config.get('gcode_axis', 'U').upper()
        if len(self.axis_id) != 1 or self.axis_id in "XYZEFN":
            raise config.error("dual_head_mesh: invalid gcode_axis '%s'"
                               % (self.axis_id,))
        self.carriage_name = config.get('carriage', None)
        self.mode = config.getchoice(
            'mode', {'auto': 'auto', 'fixed': 'fixed', 'off': 'off'}, 'auto')
        self.offset_x = config.getfloat('offset_x', 0.)
        self.offset_y = config.getfloat('offset_y', 0.)
        self.split_delta = config.getfloat('split_delta_z', .01, minval=.001)
        self.check_dist = config.getfloat('move_check_distance', 5.,
                                          minval=1.)
        self.max_adjust = config.getfloat('max_adjust', 1., above=0.)
        # Tolerance (mm) for head 2 being outside of the probed mesh area
        self.mesh_tolerance = config.getfloat('mesh_tolerance', 2., minval=0.)
        self.warned_mesh = None
        # bed_mesh must exist and must register its transform before us
        self.bed_mesh = self.printer.load_object(config, 'bed_mesh')
        self.toolhead = self.next_transform = self.dc_rail = None
        self.axis_ea = None
        self.cur_adjust = 0.
        self.last_position = [0., 0., 0., 0.]
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        self.gcode.register_command('DUAL_HEAD_MESH', self.cmd_DUAL_HEAD_MESH,
                                    desc=self.cmd_DUAL_HEAD_MESH_help)
    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        gcode_move = self.printer.lookup_object('gcode_move')
        self.next_transform = gcode_move.set_move_transform(self, force=True)
        dc = self.printer.lookup_object('dual_carriage', None)
        if dc is None:
            return
        rails = dc.dc_rails
        if self.carriage_name is not None:
            self.dc_rail = rails.get(self.carriage_name)
            if self.dc_rail is None:
                for r in rails.values():
                    if r.get_name() == self.carriage_name:
                        self.dc_rail = r
            if self.dc_rail is None:
                raise self.printer.config_error(
                    "dual_head_mesh: unknown carriage '%s' (known: %s)"
                    % (self.carriage_name, ", ".join(rails.keys())))
        else:
            duals = [r for r in dc.dual_rails if r is not None]
            if duals:
                self.dc_rail = duals[0]
    # Locate the extra axis in the toolhead position list
    def _axis_index(self):
        extra = self.toolhead.get_extra_axes()
        for i, ea in enumerate(extra):
            if ea is None or not hasattr(ea, 'get_axis_gcode_id'):
                continue
            if ea.get_axis_gcode_id() == self.axis_id:
                if ea is not self.axis_ea:
                    # Axis was (re)registered - e.g. after homing
                    self.axis_ea = ea
                    self.cur_adjust = 0.
                return i
        if self.axis_ea is not None:
            self.axis_ea = None
            self.cur_adjust = 0.
        return None
    # Position of head 2 in XY, or None if head 2 is not printing
    # simultaneously with the reference head
    def _head2_xy(self, pos):
        if self.mode == 'fixed':
            return pos[0] + self.offset_x, pos[1] + self.offset_y
        if (self.mode == 'auto' and self.dc_rail is not None
                and self.dc_rail.mode in ACTIVE_DC_MODES):
            xy = [pos[0], pos[1]]
            xy[self.dc_rail.axis] = self.dc_rail.get_axis_position(pos)
            return xy
        return None
    def _calc_adjust(self, pos):
        mesh = self.bed_mesh.get_mesh()
        if mesh is None:
            return 0.
        xy2 = self._head2_xy(pos)
        if xy2 is None:
            return 0.
        factor = self.bed_mesh.get_z_factor(pos[2])
        if not factor:
            return 0.
        self._check_mesh_range(mesh, xy2)
        adj = factor * (mesh.calc_z(xy2[0], xy2[1])
                        - mesh.calc_z(pos[0], pos[1]))
        return max(-self.max_adjust, min(self.max_adjust, adj))
    # Warn (once per mesh) if head 2 leaves the probed area - typically
    # an adaptive mesh probed only under the left head.  Outside of the
    # mesh, calc_z() just repeats the edge values, so dZ would be wrong.
    def _check_mesh_range(self, mesh, xy2):
        if self.warned_mesh is mesh:
            return
        params = mesh.get_mesh_params()
        tol = self.mesh_tolerance
        x, y = xy2
        if (params['min_x'] - tol <= x <= params['max_x'] + tol
                and params['min_y'] - tol <= y <= params['max_y'] + tol):
            return
        self.warned_mesh = mesh
        msg = ("dual_head_mesh: WARNING - head 2 at X=%.1f Y=%.1f is outside "
               "the mesh (X %.1f..%.1f, Y %.1f..%.1f). The correction there "
               "is not valid - use a full mesh or DUAL_ADAPTIVE_MESH."
               % (x, y, params['min_x'], params['max_x'],
                  params['min_y'], params['max_y']))
        logging.warning(msg)
        self.gcode.respond_info(msg)
    # Move transform interface
    def get_position(self):
        pos = list(self.next_transform.get_position())
        idx = self._axis_index()
        if idx is not None and idx < len(pos):
            pos[idx] -= self.cur_adjust
        self.last_position = pos
        return list(pos)
    def move(self, newpos, speed):
        idx = self._axis_index()
        start = self.last_position
        if idx is None or idx >= len(newpos) or len(start) != len(newpos):
            self.next_transform.move(newpos, speed)
            self.last_position = list(newpos)
            return
        dx = newpos[0] - start[0]
        dy = newpos[1] - start[1]
        dist = math.sqrt(dx * dx + dy * dy)
        last_adj = self.cur_adjust
        if dist > self.check_dist:
            checked = self.check_dist
            while checked < dist:
                t = checked / dist
                p = [s + (e - s) * t for s, e in zip(start, newpos)]
                adj = self._calc_adjust(p)
                if abs(adj - last_adj) >= self.split_delta:
                    p[idx] += adj
                    self.next_transform.move(p, speed)
                    last_adj = self.cur_adjust = adj
                checked += self.check_dist
        end_adj = self._calc_adjust(newpos)
        out = list(newpos)
        out[idx] += end_adj
        self.next_transform.move(out, speed)
        self.cur_adjust = end_adj
        self.last_position = list(newpos)
    # Status / commands
    def get_status(self, eventtime=None):
        head2 = None
        if self.toolhead is not None:
            head2 = self._head2_xy(self.last_position)
        return {'mode': self.mode, 'gcode_axis': self.axis_id,
                'current_adjust': self.cur_adjust,
                'active': head2 is not None,
                'offset_x': self.offset_x, 'offset_y': self.offset_y,
                'max_adjust': self.max_adjust}
    cmd_DUAL_HEAD_MESH_help = ("Configure second head mesh compensation "
                               "[MODE=] [OFFSET_X=] [OFFSET_Y=] [MAX_ADJUST=]")
    def cmd_DUAL_HEAD_MESH(self, gcmd):
        mode = gcmd.get('MODE', None)
        if mode is not None:
            mode = mode.lower()
            if mode not in ('auto', 'fixed', 'off'):
                raise gcmd.error("MODE must be AUTO, FIXED or OFF")
            self.mode = mode
        self.offset_x = gcmd.get_float('OFFSET_X', self.offset_x)
        self.offset_y = gcmd.get_float('OFFSET_Y', self.offset_y)
        self.max_adjust = gcmd.get_float('MAX_ADJUST', self.max_adjust,
                                         above=0.)
        st = self.get_status()
        gcmd.respond_info(
            "dual_head_mesh: mode=%s axis=%s active=%s "
            "current_adjust=%.4f offset=(%.3f, %.3f) max_adjust=%.2f\n"
            "(new mode takes effect on the next move)"
            % (st['mode'], st['gcode_axis'], st['active'],
               st['current_adjust'], self.offset_x, self.offset_y,
               self.max_adjust))

def load_config(config):
    return DualHeadMesh(config)
