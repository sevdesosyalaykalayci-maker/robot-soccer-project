"""
Date: 21.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: Reading the motion capture system of the lab (mocap4r2). The
         robots are rigid bodies on /mocap/rigid_bodies: every entry has a name
         (robot5, probe1, ...), tracking_valid and a pose. The ball is not a
         rigid body: it is an UNLABELED marker (no name) on /mocap/markers.
         The message type comes from the lab's own package, so it is not
         written into the code: it is looked up on the running system, the
         same way `ros2 topic info` does.
"""
from rosidl_runtime_py.utilities import get_message

# field names used by the lab's messages (other names are tried as well)
LIST_FIELDS = ('rigid_bodies', 'bodies', 'rigidbodies')
NAME_FIELDS = ('name', 'rigid_body_name', 'body_name')
VALID_FIELD = 'tracking_valid'
MARKER_LIST_FIELDS = ('markers',)
MARKER_NAME_FIELDS = ('name', 'marker_name')
MARKER_POSITION_FIELDS = ('position', 'translation')
OCCLUDED_FIELD = 'occluded'


def message_class(type_name):
    """
    Summary: The Python class of a message type.
    Input: type name, e.g. 'mocap_interfaces/msg/RigidBodies'
    Output: the message class
    Additional info: the package of the type must be installed and sourced.
    """
    return get_message(type_name)


def topic_type(node, topic):
    """
    Summary: The message type of a topic on the running system.
    Input: ROS 2 node, topic name
    Output: type name (e.g. 'pkg/msg/Type'), or '' while the topic is not seen yet
    Additional info: the same information as `ros2 topic info <topic>`.
    """
    found = ''
    for name, types in node.get_topic_names_and_types():
        if name == topic and types:
            found = types[0]
    return found


def first_field(message, field_names, default=None):
    """
    Summary: The value of the first field of a message that exists.
    Input: message, candidate field names, default value
    Output: the value, or the default
    Additional info: makes the code independent of small naming differences.
    """
    value = default
    found = False
    for field_name in field_names:
        if not found and hasattr(message, field_name):
            value = getattr(message, field_name)
            found = True
    return value


def tracked_bodies(message):
    """
    Summary: All validly tracked rigid bodies in one motion capture message.
    Input: the message of /mocap/rigid_bodies
    Output: list of (name, geometry_msgs/Pose)
    Additional info: bodies with tracking_valid == False (hidden from the
                     cameras) are left out, so an old or wrong pose is never
                     used.
    """
    result = []
    for body in first_field(message, LIST_FIELDS, []):
        name = first_field(body, NAME_FIELDS, '')
        valid = getattr(body, VALID_FIELD, True)
        if name and valid:
            result.append((name, body.pose))
    return result


def unlabeled_markers(message):
    """
    Summary: The positions of all unlabeled, visible markers in one marker message.
    Input: the message of /mocap/markers
    Output: list of (x, y, z)
    Additional info: markers of rigid bodies have a name ("robot7:Marker 006")
                     and are left out; so are occluded markers. The ball is
                     one of the unlabeled markers (see PlayerNode.on_markers).
    """
    result = []
    for marker in first_field(message, MARKER_LIST_FIELDS, []):
        name = first_field(marker, MARKER_NAME_FIELDS, '')
        occluded = getattr(marker, OCCLUDED_FIELD, False)
        position = first_field(marker, MARKER_POSITION_FIELDS, None)
        if not name and not occluded and position is not None:
            result.append((position.x, position.y, position.z))
    return result
