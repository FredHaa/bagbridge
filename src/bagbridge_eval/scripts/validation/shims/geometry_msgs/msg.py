from types import SimpleNamespace as NS
class TransformStamped:
    def __init__(self):
        self.header = NS(stamp=None, frame_id='')
        self.child_frame_id = ''
        self.transform = NS(translation=NS(x=0, y=0, z=0), rotation=NS(x=0, y=0, z=0, w=1))
class PoseStamped: pass
