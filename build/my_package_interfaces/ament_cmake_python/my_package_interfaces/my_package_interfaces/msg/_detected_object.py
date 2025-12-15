# generated from rosidl_generator_py/resource/_idl.py.em
# with input from my_package_interfaces:msg/DetectedObject.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_DetectedObject(type):
    """Metaclass of message 'DetectedObject'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('my_package_interfaces')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'my_package_interfaces.msg.DetectedObject')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__detected_object
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__detected_object
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__detected_object
            cls._TYPE_SUPPORT = module.type_support_msg__msg__detected_object
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__detected_object

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class DetectedObject(metaclass=Metaclass_DetectedObject):
    """Message class 'DetectedObject'."""

    __slots__ = [
        '_object_id',
        '_class_name',
        '_x',
        '_y',
        '_z',
        '_radius',
        '_width',
        '_height',
        '_depth',
        '_confidence',
        '_tracking_id',
        '_stack_level',
        '_support_object_id',
        '_occlusion_prob',
        '_grasp_score',
        '_is_target',
    ]

    _fields_and_field_types = {
        'object_id': 'string',
        'class_name': 'string',
        'x': 'float',
        'y': 'float',
        'z': 'float',
        'radius': 'float',
        'width': 'float',
        'height': 'float',
        'depth': 'float',
        'confidence': 'float',
        'tracking_id': 'int32',
        'stack_level': 'int32',
        'support_object_id': 'string',
        'occlusion_prob': 'float',
        'grasp_score': 'float',
        'is_target': 'boolean',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.object_id = kwargs.get('object_id', str())
        self.class_name = kwargs.get('class_name', str())
        self.x = kwargs.get('x', float())
        self.y = kwargs.get('y', float())
        self.z = kwargs.get('z', float())
        self.radius = kwargs.get('radius', float())
        self.width = kwargs.get('width', float())
        self.height = kwargs.get('height', float())
        self.depth = kwargs.get('depth', float())
        self.confidence = kwargs.get('confidence', float())
        self.tracking_id = kwargs.get('tracking_id', int())
        self.stack_level = kwargs.get('stack_level', int())
        self.support_object_id = kwargs.get('support_object_id', str())
        self.occlusion_prob = kwargs.get('occlusion_prob', float())
        self.grasp_score = kwargs.get('grasp_score', float())
        self.is_target = kwargs.get('is_target', bool())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.__slots__, self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s[1:] + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.object_id != other.object_id:
            return False
        if self.class_name != other.class_name:
            return False
        if self.x != other.x:
            return False
        if self.y != other.y:
            return False
        if self.z != other.z:
            return False
        if self.radius != other.radius:
            return False
        if self.width != other.width:
            return False
        if self.height != other.height:
            return False
        if self.depth != other.depth:
            return False
        if self.confidence != other.confidence:
            return False
        if self.tracking_id != other.tracking_id:
            return False
        if self.stack_level != other.stack_level:
            return False
        if self.support_object_id != other.support_object_id:
            return False
        if self.occlusion_prob != other.occlusion_prob:
            return False
        if self.grasp_score != other.grasp_score:
            return False
        if self.is_target != other.is_target:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def object_id(self):
        """Message field 'object_id'."""
        return self._object_id

    @object_id.setter
    def object_id(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'object_id' field must be of type 'str'"
        self._object_id = value

    @builtins.property
    def class_name(self):
        """Message field 'class_name'."""
        return self._class_name

    @class_name.setter
    def class_name(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'class_name' field must be of type 'str'"
        self._class_name = value

    @builtins.property
    def x(self):
        """Message field 'x'."""
        return self._x

    @x.setter
    def x(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'x' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'x' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._x = value

    @builtins.property
    def y(self):
        """Message field 'y'."""
        return self._y

    @y.setter
    def y(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'y' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'y' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._y = value

    @builtins.property
    def z(self):
        """Message field 'z'."""
        return self._z

    @z.setter
    def z(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'z' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'z' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._z = value

    @builtins.property
    def radius(self):
        """Message field 'radius'."""
        return self._radius

    @radius.setter
    def radius(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'radius' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'radius' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._radius = value

    @builtins.property
    def width(self):
        """Message field 'width'."""
        return self._width

    @width.setter
    def width(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'width' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'width' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._width = value

    @builtins.property
    def height(self):
        """Message field 'height'."""
        return self._height

    @height.setter
    def height(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'height' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'height' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._height = value

    @builtins.property
    def depth(self):
        """Message field 'depth'."""
        return self._depth

    @depth.setter
    def depth(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'depth' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'depth' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._depth = value

    @builtins.property
    def confidence(self):
        """Message field 'confidence'."""
        return self._confidence

    @confidence.setter
    def confidence(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'confidence' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'confidence' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._confidence = value

    @builtins.property
    def tracking_id(self):
        """Message field 'tracking_id'."""
        return self._tracking_id

    @tracking_id.setter
    def tracking_id(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'tracking_id' field must be of type 'int'"
            assert value >= -2147483648 and value < 2147483648, \
                "The 'tracking_id' field must be an integer in [-2147483648, 2147483647]"
        self._tracking_id = value

    @builtins.property
    def stack_level(self):
        """Message field 'stack_level'."""
        return self._stack_level

    @stack_level.setter
    def stack_level(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'stack_level' field must be of type 'int'"
            assert value >= -2147483648 and value < 2147483648, \
                "The 'stack_level' field must be an integer in [-2147483648, 2147483647]"
        self._stack_level = value

    @builtins.property
    def support_object_id(self):
        """Message field 'support_object_id'."""
        return self._support_object_id

    @support_object_id.setter
    def support_object_id(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'support_object_id' field must be of type 'str'"
        self._support_object_id = value

    @builtins.property
    def occlusion_prob(self):
        """Message field 'occlusion_prob'."""
        return self._occlusion_prob

    @occlusion_prob.setter
    def occlusion_prob(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'occlusion_prob' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'occlusion_prob' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._occlusion_prob = value

    @builtins.property
    def grasp_score(self):
        """Message field 'grasp_score'."""
        return self._grasp_score

    @grasp_score.setter
    def grasp_score(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'grasp_score' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'grasp_score' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._grasp_score = value

    @builtins.property
    def is_target(self):
        """Message field 'is_target'."""
        return self._is_target

    @is_target.setter
    def is_target(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'is_target' field must be of type 'bool'"
        self._is_target = value
