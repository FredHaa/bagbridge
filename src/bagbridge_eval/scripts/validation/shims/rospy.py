"""Stand-in for rospy: no ROS master, static time."""
def init_node(*a, **k): pass
def spin(): raise SystemExit(0)
INFO = 2
class Time:
    @staticmethod
    def now(): return 0
def Duration(x=0): return x
