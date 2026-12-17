"""Keep the runnable configuration reference aligned with the public task options."""

import re
from dataclasses import fields

import yaml

from tests import ROOT
from tshub import Scenario, SumoConfig, TSHub
from tshub.scenario.events.routes import KINDS
from tshub.scenario.network import NetworkConfig
from tshub.sim.aircraft.actions import ACTION_TYPES
from tshub.sim.aircraft.dynamics import DYNAMICS, EnergyParams, MultirotorParams
from tshub.sim.config import (
    AircraftConfig,
    PersonConfig,
    PersonSpawn,
    Spawn,
    TrafficLightConfig,
    V2XConfig,
    VehicleConfig,
)
from tshub.sim.settings import SimulationSettings
from tshub.sim.traffic_light.actions import TLS_ACTIONS
from tshub.sim.v2x.channels import A2GParams, RadioParams
from tshub.sim.vehicle.actions import BEHAVIORS, TRACKERS, BicycleParams

REFERENCE = ROOT / "examples/config_reference.tshub.yaml"


def test_reference_fields_and_choices():
    text = REFERENCE.read_text(encoding="utf-8")
    task = yaml.safe_load(text)
    modules = task["modules"]
    vehicle, person, radio = modules["vehicle"], modules["person"], modules["v2x"]
    drone = task["aircraft"]["uav_1"]

    def names(cls):
        return {field.name for field in fields(cls)}

    assert task["simulation"].keys() == names(SimulationSettings)
    assert task["ground"]["network"].keys() == names(NetworkConfig)
    assert vehicle.keys() == names(VehicleConfig)
    assert vehicle["spawn"]["cav"].keys() == names(Spawn)
    assert vehicle["tracker_params"].keys() == names(BicycleParams)
    assert person.keys() == names(PersonConfig)
    assert person["spawn"]["walker"].keys() == names(PersonSpawn)
    assert modules["traffic_light"].keys() == names(TrafficLightConfig)
    assert radio.keys() == names(V2XConfig) - {"periodic"}
    assert radio["a2g"].keys() == names(A2GParams)
    for params in radio["radio"].values():
        assert params.keys() == names(RadioParams)
    assert drone.keys() == names(AircraftConfig) - {"custom_update_cover_radius"}
    # Let the episode seed determine gusts unless the user explicitly overrides it.
    assert drone["dynamics_params"].keys() == names(MultirotorParams) - {"seed"}
    assert drone["energy_params"].keys() == names(EnergyParams)

    # Alternative choices are explained in comments next to the active example.
    words = set(re.findall(r"[a-zA-Z_][a-zA-Z_0-9]*", text))
    for choices in (
        BEHAVIORS,
        TRACKERS,
        TLS_ACTIONS,
        ACTION_TYPES,
        DYNAMICS,
        KINDS,
    ):
        assert not set(choices) - words


def test_reference_runs():
    scene = Scenario.load(REFERENCE)
    with TSHub(scene, sumo=SumoConfig(libsumo=True), recorder=False) as task:
        task.reset()
        state, info = task.step()
        assert info["time"] == 0.1
        assert "cav" in state["vehicle"] and "walker" in state["person"]
        assert "uav_1" in state["aircraft"]
        assert {"v2x", "lane", "edge", "traffic_light"} <= state.keys()
