from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from .core.grid import Point


class TfPose:

    def __init__(self, node: Node, map_frame: str, base_frame: str) -> None:
        self._logger = node.get_logger()
        self._map_frame = map_frame
        self._base_frame = base_frame
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)

    def available(self) -> bool:
        return self._buffer.can_transform(self._map_frame, self._base_frame, Time())

    def position(self) -> Point | None:
        try:
            transform = self._buffer.lookup_transform(self._map_frame, self._base_frame, Time())
        except TransformException as error:
            self._logger.warn(f'No current pose: {error}')
            return None
        translation = transform.transform.translation
        return translation.x, translation.y
