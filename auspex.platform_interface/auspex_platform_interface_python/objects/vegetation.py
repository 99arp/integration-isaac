from scipy.spatial.transform import Rotation
from ..utils.terminal_logger import warn


CYAN    = "\x1b[38;5;51m"


TREE_MODELS = [
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Black_Oak.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Fraxinus.usd",
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Sugar_Maple.usd"
]




class Forest:
    
    def __init__(self,terrain_path, density, area_size):
        warn(f"{CYAN}Started forest with density {density} and area size {area_size}")