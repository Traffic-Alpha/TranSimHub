import pytest

from tests import JUNCTION
from tshub import SumoConfig, TSHub


@pytest.fixture
def task():
    """Factory for fast in-process scenarios. Use each instance as a context manager."""

    def create(**modules):
        return TSHub(JUNCTION, step_length=0.1, sumo=SumoConfig(libsumo=True), **modules)

    return create
