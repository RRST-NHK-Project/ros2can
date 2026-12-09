from __future__ import annotations

from ros2can.device_profiles import BUILTIN_PROFILES, SLOT_COUNT


def test_var_profile_matches_firmware_slot_layout():
    """BOARD_VARのスロット位置(ファームのpin_ctrl_task.cpp BOARD_VAR節)と一致すること。"""
    profile = BUILTIN_PROFILES["xiao_var_can_host"]
    assert profile.node_count == 4
    assert profile.slots_per_node == 5

    tx = {ch.index: ch.label for ch in profile.tx}
    rx = {ch.index: ch.label for ch in profile.rx}
    # 24スロットを重複・欠けなく使う
    assert sorted(ch.index for ch in profile.tx) == list(range(SLOT_COUNT))
    assert sorted(ch.index for ch in profile.rx) == list(range(SLOT_COUNT))

    for node in range(4):
        base = node * 5
        prefix = f"N{node + 1}"
        assert tx[base + 0] == f"{prefix} TR1"
        assert tx[base + 1] == f"{prefix} TR2"
        assert tx[base + 3] == f"{prefix} MD1"
        assert [rx[base + i] for i in range(5)] == [
            f"{prefix} {name}" for name in ("SW1", "SW2", "SW3", "ENC1", "ENC2")]
