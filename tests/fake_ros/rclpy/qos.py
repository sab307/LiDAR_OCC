class QoSProfile(object):
    def __init__(self, **kw):
        self.kw = kw


class _Enum(object):
    KEEP_LAST = RELIABLE = TRANSIENT_LOCAL = 1


QoSHistoryPolicy = QoSReliabilityPolicy = QoSDurabilityPolicy = _Enum
qos_profile_sensor_data = QoSProfile()
