"""Danh sách bộ điều khiển bay. Tên ở đây dùng cho tham số `controller` của node."""
from .adrc.controller import ADRCController
from .fuzzy_adrc.controller import FuzzyADRCController
from .fuzzy_smc.controller import FuzzySMCController
from .pid.controller import PIDController
from .rbf_adrc.controller import RBFADRCController
from .rbf_smc.controller import RBFSMCController
from .smc.controller import SMCController

CONTROLLERS = {c.NAME: c for c in (
    PIDController, SMCController, ADRCController, RBFADRCController,
    FuzzyADRCController, FuzzySMCController, RBFSMCController)}


def make_controller(name: str, model):
    try:
        return CONTROLLERS[name](model)
    except KeyError:
        raise ValueError(f"controller phải là một trong {sorted(CONTROLLERS)}") from None
