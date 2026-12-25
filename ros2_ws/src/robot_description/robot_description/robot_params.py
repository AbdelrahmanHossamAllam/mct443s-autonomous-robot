"""Load the one config file used by every node.

Setting ROBOT_PARAMS_FILE to another file is only for trying values during tuning.
"""
import os

from ament_index_python.packages import get_package_share_directory
import yaml


def params_path():
    share = get_package_share_directory('robot_description')
    return os.environ.get('ROBOT_PARAMS_FILE') or share + '/config/robot_params.yaml'


def load_params():
    with open(params_path()) as f:
        return yaml.safe_load(f)
