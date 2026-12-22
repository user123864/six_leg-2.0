"""One CAN owner; explicit all-18 grant and a separate commissioning codec."""
from single_leg_can import SingleLegCAN
from single_motor_can import SingleMotorCAN
from whole_body_motion import effective_profile,JOINTS


class BodyCodec(SingleMotorCAN):
    def gain_limits(self,motor):
        return motor['operating_limits']['kp_max'],motor['operating_limits']['kd_max']


class WholeBodyCAN(SingleLegCAN):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.body_codec=None
        if 'whole_body' in self.profile['profile'].get('allowed_control_modes',[]):
            p=effective_profile(self.profile);self.body_codec=BodyCodec.__new__(BodyCodec)
            self.body_codec.rows={m['joint']:m for m in p['motors']}

    def select_body(self):
        if self.body_codec is None or set(self.rows)!=set(JOINTS):raise ValueError('Whole-body CAN mode is not configured')
        self.selection_mode='whole_body';self.selected_group=frozenset(JOINTS);self.selected=None

    def _is_selected(self,name):
        if getattr(self,'selection_mode',None)=='whole_body':return name in self.selected_group
        return super()._is_selected(name)

    def enable(self,name):
        if self.selection_mode=='whole_body':
            if name not in self.selected_group:raise ValueError('Whole-body motor grant missing')
            return self._send(name,b'\xff'*7+b'\xfc','enable')
        return super().enable(name)

    def encode(self,*args):
        if self.selection_mode=='whole_body':return self.body_codec.encode(*args)
        return super().encode(*args)
