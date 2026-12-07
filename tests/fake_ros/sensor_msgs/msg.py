from rclpy import _Stamp


class _Header(object):
    def __init__(self):
        self.stamp = _Stamp()
        self.frame_id = ""


class Image(object):
    def __init__(self):
        self.header = _Header()
        self.height = self.width = self.step = 0
        self.encoding = ""
        self.is_bigendian = 0
        self.data = b""


class PointField(object):
    def __init__(self, name="", offset=0, datatype=0, count=0):
        self.name, self.offset, self.datatype, self.count = name, offset, datatype, count


class PointCloud2(object):
    def __init__(self):
        self.header = _Header()
        self.height = self.width = self.point_step = self.row_step = 0
        self.fields = []
        self.is_bigendian = False
        self.is_dense = False
        self.data = b""
