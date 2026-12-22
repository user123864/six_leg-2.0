"""Same exclusive CAN transport; grants exactly one leg for a joint batch."""
from single_motor_can import SingleMotorCAN


class SingleLegCAN(SingleMotorCAN):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.selection_mode='single_motor';self.selected_group=frozenset()

    def select_leg(self,names):
        names=tuple(names)
        if len(names)!=3 or len(set(names))!=3 or any(n not in self.rows for n in names) or len({n[:2] for n in names})!=1:
            raise ValueError('Requires exactly three joints on one leg')
        leg=names[0][:2]
        if set(names)!={leg+'_'+kind+'_joint' for kind in ('coxa','femur','tibia')}:
            raise ValueError('Invalid leg joint set')
        self.selection_mode='single_leg';self.selected_group=frozenset(names);self.selected=None

    def select_motor(self,name):
        if name not in self.rows:raise ValueError('Unknown motor')
        self.selection_mode='single_motor';self.selected_group=frozenset();self.selected=name

    def _is_selected(self,name):
        if getattr(self,'selection_mode','single_motor')=='single_leg':return name in self.selected_group
        return super()._is_selected(name)

    def enable(self,name):
        if self.selection_mode=='single_leg':
            if name not in self.selected_group:raise ValueError('Only the selected leg may enable')
            return self._send(name,b'\xff'*7+b'\xfc','enable')
        return super().enable(name)

    def disable_all(self):
        result=super().disable_all();self.selected_group=frozenset()
        return result
