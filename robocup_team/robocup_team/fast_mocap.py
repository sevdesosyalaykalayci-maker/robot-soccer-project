"""
Date: 21.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: Fast reading of the motion capture messages straight from their bytes
         (CDR, the format ROS 2 sends). The normal way builds a Python object
         for every body and every marker, 240 messages per second; on the
         Raspberry Pi that takes so long that the positions arrive late and
         in bursts. Here only the needed numbers are read.
         Layout (mocap4r2_interfaces):
           RigidBodies: Header, uint64 frame_number, RigidBody[] rigid_bodies
           RigidBody:   int32 id, string name, bool tracking_valid,
                        Pose pose (7 x float64), float32 mean_error, Marker[] markers
           Markers:     Header, uint64 frame_number, Marker[] markers
           Marker:      int32 id, string name, Point position (3 x float64),
                        bool occluded, float32 residual
"""
import struct

ENCAPSULATION_SIZE = 4      # bytes before the data (format and options)
POSE_FLOATS = 7             # position x y z, orientation x y z w

_INT32 = struct.Struct('<i')
_UINT32 = struct.Struct('<I')
_FLOAT64_3 = struct.Struct('<3d')
_FLOAT64_7 = struct.Struct('<7d')


class _Reader:
    """
    Summary: Walks through the bytes of one message.
    Additional info: members data, position (relative to the data start, as
                     CDR aligns to it), little (True for little-endian).
    """

    def __init__(self, data):
        """
        Summary: Starts after the encapsulation header.
        Input: the serialized message (bytes)
        Output: -
        Additional info: only little-endian messages are supported (Raspberry Pi and PC).
        """
        if data[1] not in (1, 3):
            raise ValueError('only little-endian CDR is supported')
        self.data = memoryview(data)[ENCAPSULATION_SIZE:]
        self.position = 0

    def align(self, size):
        """
        Summary: Skips padding so the next value starts at a multiple of size.
        Input: size of the next value in bytes
        Output: -
        Additional info: -
        """
        self.position += (-self.position) % size

    def uint32(self):
        """
        Summary: Reads an unsigned 32-bit number.
        Input: -
        Output: the number
        Additional info: -
        """
        self.align(4)
        value = _UINT32.unpack_from(self.data, self.position)[0]
        self.position += 4
        return value

    def string(self):
        """
        Summary: Reads a string (length incl. the closing zero, then the characters).
        Input: -
        Output: the string
        Additional info: -
        """
        length = self.uint32()
        text = bytes(self.data[self.position:self.position + length - 1]).decode('utf-8', 'replace')
        self.position += length
        return text

    def skip_string(self):
        """
        Summary: Skips a string without decoding it.
        Input: -
        Output: -
        Additional info: -
        """
        length = self.uint32()      # read first: it moves the position
        self.position += length

    def boolean(self):
        """
        Summary: Reads a bool (one byte).
        Input: -
        Output: True or False
        Additional info: -
        """
        value = self.data[self.position] != 0
        self.position += 1
        return value

    def float64s(self, packer):
        """
        Summary: Reads several 64-bit floats.
        Input: struct packer for the count
        Output: tuple of floats
        Additional info: -
        """
        self.align(8)
        values = packer.unpack_from(self.data, self.position)
        self.position += packer.size
        return values

    def skip_header(self):
        """
        Summary: Skips std_msgs/Header and the uint64 frame_number.
        Input: -
        Output: -
        Additional info: -
        """
        self.position += 8          # stamp: int32 sec, uint32 nanosec
        self.skip_string()          # frame_id
        self.align(8)
        self.position += 8          # frame_number

    def skip_markers(self):
        """
        Summary: Skips a Marker[] sequence.
        Input: -
        Output: -
        Additional info: -
        """
        for _ in range(self.uint32()):
            self.align(4)
            self.position += 4      # int32 id
            self.skip_string()
            self.align(8)
            self.position += 24     # position
            self.position += 1      # occluded
            self.align(4)
            self.position += 4      # residual


def stamp(data):
    """
    Summary: Time stamp of a mocap4r2 message (header.stamp) in seconds.
    Input: data (bytes)
    Output: seconds (float), 0.0 if not readable
    Additional info: the stamp is the first field after the encapsulation.
    """
    try:
        seconds, nanoseconds = struct.unpack_from('<iI', data, ENCAPSULATION_SIZE)
    except struct.error:
        return 0.0
    return seconds + 1e-9 * nanoseconds


def rigid_bodies(data, wanted_names):
    """
    Summary: Reads the poses of the wanted bodies from a serialized RigidBodies message.
    Input: data (bytes), wanted_names (set of body names, or None for all)
    Output: list of (name, (x, y, z, qx, qy, qz, qw)) for validly tracked wanted bodies
    Additional info: the markers of the bodies are skipped.
    """
    reader = _Reader(data)
    reader.skip_header()
    found = []
    for _ in range(reader.uint32()):
        reader.align(4)
        reader.position += 4                    # id
        name = reader.string()
        tracking_valid = reader.boolean()
        pose = reader.float64s(_FLOAT64_7)
        reader.align(4)
        reader.position += 4                    # mean_error
        reader.skip_markers()
        if tracking_valid and (wanted_names is None or name in wanted_names):
            found.append((name, pose))
    return found


def unlabeled_markers(data):
    """
    Summary: Reads the unlabeled, visible markers from a serialized Markers message.
    Input: data (bytes)
    Output: list of (x, y, z)
    Additional info: unlabeled = empty name (id -1); occluded markers are skipped.
    """
    reader = _Reader(data)
    reader.skip_header()
    found = []
    for _ in range(reader.uint32()):
        reader.align(4)
        reader.position += 4                    # id
        name_length = reader.uint32()
        reader.position += name_length
        position = reader.float64s(_FLOAT64_3)
        occluded = reader.boolean()
        reader.align(4)
        reader.position += 4                    # residual
        if name_length <= 1 and not occluded:
            found.append(position)
    return found
