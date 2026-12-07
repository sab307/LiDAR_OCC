import rclpy


class _Param(object):
    def __init__(self, value):
        self.value = value


class _Logger(object):
    def __init__(self):
        self.lines = []

    def _log(self, level, text):
        self.lines.append((level, text))

    def info(self, text):
        self._log("info", text)

    def warn(self, text):
        self._log("warn", text)

    def error(self, text):
        self._log("error", text)


class _Publisher(object):
    def __init__(self, topic):
        self.topic = topic

    def publish(self, msg):
        for cb in list(rclpy._BUS.get(self.topic, [])):
            cb(msg)


class Node(object):
    def __init__(self, name):
        self._name = name
        self._logger = _Logger()
        self.timers = []

    def declare_parameter(self, name, default=None):
        value = rclpy.PARAM_OVERRIDES.get(self._name, {}).get(name, default)
        if default is not None and type(value) is not type(default):
            raise TypeError("parameter %s: expected %s" % (name, type(default).__name__))
        return _Param(value)

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return rclpy._Clock()

    def create_publisher(self, msg_type, topic, qos):
        return _Publisher(topic.lstrip("/"))

    def create_subscription(self, msg_type, topic, callback, qos):
        rclpy._BUS.setdefault(topic.lstrip("/"), []).append(callback)

    def create_timer(self, period, callback):
        self.timers.append(callback)

    def destroy_node(self):
        pass
