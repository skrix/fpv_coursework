from nav_msgs.msg import OccupancyGrid

from .core.grid import Grid


class Messages:

    @staticmethod
    def to_grid(message: OccupancyGrid) -> Grid:
        info = message.info
        return Grid(
            resolution=info.resolution,
            width=info.width,
            height=info.height,
            origin_x=info.origin.position.x,
            origin_y=info.origin.position.y,
            data=message.data,
        )
