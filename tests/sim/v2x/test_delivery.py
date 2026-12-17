import pytest

from tshub import SimClock, V2XConfig
from tshub.sim.v2x.messages import Message, Periodic
from tshub.sim.v2x.module import V2XModule


def test_delivery_and_observation_isolation():
    clock = SimClock()
    config = V2XConfig(rsu={"light": (0, 0)}, vehicles="all", shadowing=False, max_range=50)
    channel = V2XModule(None, clock, config, seed=42)
    state = {
        "vehicle": {"car": {"position": (4, 5)}, "far": {"position": (60, 0)}},
        "aircraft": {"camera": {"position": (0, 0, 15)}},
    }
    channel.synchronize(state)
    assert set(channel.neighbors("light")) == {"car", "camera"}
    assert channel.link("camera", "light")["rate_bps"] > 0
    packet = Message("camera", "light", {"pixels": b"rgb"})
    channel.prepare({"camera": [packet]})
    channel.apply(channel.prepare({"camera": [Message("camera", "far")]}))
    channel.apply(channel.prepare({"camera": [packet, Message("camera", "broadcast", payload=1)]}))
    assert "camera" not in channel.ready()
    channel.synchronize(state)
    assert channel.observe() == {}
    clock.now_ms = 1000
    channel.synchronize(state)
    obs = channel.observe()
    obs["light"][0]["payload"].clear()
    assert channel.observe()["light"][0]["payload"] == {"pixels": b"rgb"}
    assert channel.stats["delivered"] == 3 and channel.stats["lost_range"] == 1
    assert "camera" in channel.ready()
    channel.apply(channel.prepare({"light": [Message("light", "car")]}))
    clock.now_ms = 2000
    channel.synchronize({})
    assert channel.stats["lost_left"] == 1
    channel.apply(channel.prepare({"camera": [packet]}))
    assert set(channel.rejected) == {"camera"}
    with pytest.raises(ValueError):
        channel.prepare({"light": [packet]})
    with pytest.raises(TypeError):
        channel.prepare({"light": 1})


def test_periodic_messages_see_private_state():
    rule = Periodic("aircraft", lambda name, ctx: ctx.obs["aircraft"][name]["position"], interval=1)
    clock = SimClock()
    channel = V2XModule(None, clock, V2XConfig(rsu={"a": (1, 1)}, periodic=[rule]), seed=3)
    state = {"aircraft": {"u": {"position": [0, 0, 20]}}}
    channel.synchronize(state)
    state["aircraft"]["u"]["position"][0] = 999
    channel.before_step()
    clock.now_ms = 1000
    channel.synchronize(state)
    assert channel.observe()["a"][0]["payload"] == [0, 0, 20]


def test_broadcast_and_unicast_outage(monkeypatch):
    channel = V2XModule(None, SimClock(), V2XConfig(rsu={"a": (0, 0), "b": (1, 1)}), seed=3)
    channel.synchronize({})
    monkeypatch.setattr(channel.channel, "sample_snr", lambda *_: 0.0)
    channel.apply(channel.prepare({"a": [Message("a", "b", b"test"), Message("a", "broadcast", b"test")]}))
    assert channel.stats["lost_channel"] == 2 and not channel.in_flight
    assert "a" not in channel.ready()
    channel.clock.now_ms = 100
    assert "a" in channel.ready()


def test_no_rsu_and_duplicate_entity_ids():
    channel = V2XModule(None, SimClock(), V2XConfig(rsu=None, vehicles="all"))
    channel.synchronize({})
    assert channel.ready() == []
    with pytest.raises(ValueError):
        channel.synchronize(
            {"vehicle": {"same": {"position": (1, 1)}}, "aircraft": {"same": {"position": (1, 1, 3)}}}
        )
