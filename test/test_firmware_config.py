import os

import pytest

from ros2can.firmware_config import (
    FirmwareConfig, apply_config, delete_project, diff_lines, generate_project,
    parse_config, validate_output_name,
)

SAMPLE = """\
#pragma once
#include <Arduino.h>

// IDの設定
#define DEVICE_ID 21

// CAN_IDは3桁形式
#define CAN_ID 101

// モードの設定，どれか一つをコメントアウト解除すること
// #define MODE_CAN
// #define MODE_CAN_HOST
// #define MODE_IO
// #define MODE_DEBUG
// #define MODE_CAN_MONITOR
#define MODE_ROBOMAS
// #define MODE_CUBEMARS

#define BOARD_SOKI 1 // 基板A
#define BOARD_MES 2
#define BOARD_VARIANT BOARD_SOKI

#define MULTI1 0
#define MULTI2 1
#define MULTI3 0

#define ENC1_MD 1
#define ENC2_MD 0
#define ENC2_SW 0
#define ENC1_TR 0

#define SERVO_PWM_FREQ 50
#define SERVO_PWM_RESOLUTION 14

#define SERVO1_MIN_US 500
#define SERVO1_MAX_US 2500
#define SERVO1_MIN_DEG 0
#define SERVO1_MAX_DEG 270
#define SERVO1_INIT_DEG 0

#define SERVO2_MIN_US 500
#define SERVO2_MAX_US 2500
#define SERVO2_MIN_DEG 0
#define SERVO2_MAX_DEG 270
#define SERVO2_INIT_DEG 0

#define SERVO3_MIN_US 500
#define SERVO3_MAX_US 2500
#define SERVO3_MIN_DEG 0
#define SERVO3_MAX_DEG 270
#define SERVO3_INIT_DEG 0

#define SERVO4_MIN_US 500
#define SERVO4_MAX_US 2500
#define SERVO4_MIN_DEG 0
#define SERVO4_MAX_DEG 270
#define SERVO4_INIT_DEG 0

#define SERVO5_MIN_US 500
#define SERVO5_MAX_US 2500
#define SERVO5_MIN_DEG 0
#define SERVO5_MAX_DEG 270
#define SERVO5_INIT_DEG 0

#define ENABLE_LED 1

#define MD_PWM_FREQ 20000
#define MD_PWM_RESOLUTION 8

#define CAN_NODE_COUNT 4
#define CAN_HOST_DIAG_ENABLE 0

#define ROBOMAS_KP_VEL 0.8f
"""

FIRMWARE_CONFIG_PATH = os.path.join(
    os.path.dirname(__file__), "..", "firmware", "xiao-esp32-s3_can2io", "src", "config.hpp")


def test_parse_config_reads_expected_values():
    cfg = parse_config(SAMPLE)
    assert cfg.device_id == 21
    assert cfg.can_id == 101
    assert cfg.mode == "ROBOMAS"
    assert cfg.multi == [0, 1, 0]
    assert cfg.enc_md == [1, 0]
    assert cfg.enc2_sw == 0
    assert cfg.enc1_tr == 0
    assert cfg.board_variant == "BOARD_SOKI"
    assert cfg.available_boards == ["BOARD_SOKI", "BOARD_MES"]
    assert cfg.available_modes == [
        "CAN", "CAN_HOST", "IO", "DEBUG", "CAN_MONITOR", "ROBOMAS", "CUBEMARS"]
    assert cfg.servo_min_us == [500] * 5
    assert cfg.servo_max_us == [2500] * 5
    assert cfg.servo_min_deg == [0] * 5
    assert cfg.servo_max_deg == [270] * 5
    assert cfg.servo_init_deg == [0] * 5
    assert cfg.servo_pwm_freq == 50
    assert cfg.servo_pwm_resolution == 14
    assert cfg.md_pwm_freq == 20000
    assert cfg.md_pwm_resolution == 8
    assert cfg.enable_led == 1
    assert cfg.can_host_diag_enable == 0


def test_apply_config_changes_only_targeted_lines():
    cfg = parse_config(SAMPLE)
    cfg.device_id = 22
    cfg.can_id = 102
    cfg.multi = [1, 1, 1]
    cfg.enc_md = [0, 0]
    cfg.mode = "CAN_HOST"

    new_text = apply_config(SAMPLE, cfg)
    changes = diff_lines(SAMPLE, new_text)

    changed_line_contents = {new for _, _old, new in changes}
    assert "#define DEVICE_ID 22" in changed_line_contents
    assert "#define CAN_ID 102" in changed_line_contents
    assert "#define MULTI1 1" in changed_line_contents
    assert "// #define MODE_ROBOMAS" in changed_line_contents
    assert "#define MODE_CAN_HOST" in changed_line_contents

    # チューニング値の行は変化しない
    assert "#define ROBOMAS_KP_VEL 0.8f" in new_text
    # 変更した行以外は完全一致
    old_lines = SAMPLE.splitlines()
    new_lines = new_text.splitlines()
    changed_indices = {i - 1 for i, _o, _n in changes}
    for i, (o, n) in enumerate(zip(old_lines, new_lines)):
        if i not in changed_indices:
            assert o == n


def test_apply_config_changes_servo_and_advanced_macros():
    cfg = parse_config(SAMPLE)
    cfg.servo_min_deg = [10, 0, 0, 0, 0]
    cfg.servo_max_deg = [170, 270, 270, 270, 270]
    cfg.servo_init_deg = [90, 0, 0, 0, 0]
    cfg.md_pwm_freq = 10000

    new_text = apply_config(SAMPLE, cfg)
    changes = diff_lines(SAMPLE, new_text)
    changed_line_contents = {new for _, _old, new in changes}

    assert "#define SERVO1_MIN_DEG 10" in changed_line_contents
    assert "#define SERVO1_MAX_DEG 170" in changed_line_contents
    assert "#define SERVO1_INIT_DEG 90" in changed_line_contents
    assert "#define MD_PWM_FREQ 10000" in changed_line_contents
    # CAN_NODE_COUNTは基板ごとに#if分岐するためGUIの対象外(書き換えない)
    assert "#define CAN_NODE_COUNT 4" in new_text
    # SERVO2-4は変更していないので変化なし
    assert "#define SERVO2_MIN_DEG 0" in new_text
    assert "#define SERVO2_MAX_DEG 270" in new_text

    reparsed = parse_config(new_text)
    assert reparsed.servo_min_deg == [10, 0, 0, 0, 0]
    assert reparsed.md_pwm_freq == 10000


def test_apply_config_reparses_back_to_same_values():
    cfg = parse_config(SAMPLE)
    cfg.mode = "IO"
    new_text = apply_config(SAMPLE, cfg)
    reparsed = parse_config(new_text)
    assert reparsed.mode == "IO"
    assert reparsed.available_modes == cfg.available_modes


def test_apply_config_rejects_unknown_mode():
    cfg = parse_config(SAMPLE)
    cfg.mode = "NOT_A_REAL_MODE"
    with pytest.raises(ValueError):
        apply_config(SAMPLE, cfg)


def test_apply_config_rejects_unknown_board():
    cfg = parse_config(SAMPLE)
    cfg.board_variant = "BOARD_NOT_REAL"
    with pytest.raises(ValueError):
        apply_config(SAMPLE, cfg)


def test_parse_config_rejects_missing_macro():
    text = SAMPLE.replace("#define DEVICE_ID 21\n", "")
    with pytest.raises(ValueError):
        parse_config(text)


def test_no_op_apply_is_idempotent_on_real_firmware_file():
    if not os.path.exists(FIRMWARE_CONFIG_PATH):
        pytest.skip("firmware/xiao-esp32-s3_can2io (submodule) not checked out")
    with open(FIRMWARE_CONFIG_PATH, "r", encoding="utf-8") as f:
        original = f.read()
    cfg = parse_config(original)
    regenerated = apply_config(original, cfg)
    assert regenerated == original


def test_select_board_var_on_real_firmware_file():
    if not os.path.exists(FIRMWARE_CONFIG_PATH):
        pytest.skip("firmware/xiao-esp32-s3_can2io (submodule) not checked out")
    with open(FIRMWARE_CONFIG_PATH, "r", encoding="utf-8") as f:
        original = f.read()
    cfg = parse_config(original)
    assert "BOARD_VAR" in cfg.available_boards

    cfg.board_variant = "BOARD_VAR"
    changes = diff_lines(original, apply_config(original, cfg))
    assert [new for _, _old, new in changes] == ["#define BOARD_VARIANT BOARD_VAR"]


def test_parse_config_defaults_enc1_tr_when_line_is_missing():
    # ENC1_TRは後から追加した行。古い生成物(行が無い)も読めること
    old_text = SAMPLE.replace("#define ENC1_TR 0\n", "")
    cfg = parse_config(old_text)
    assert cfg.enc1_tr == 0
    assert apply_config(old_text, cfg) == old_text


def test_apply_config_switches_enc1_tr_only():
    cfg = parse_config(SAMPLE)
    cfg.enc1_tr = 1
    new_text = apply_config(SAMPLE, cfg)
    assert [new for _, _old, new in diff_lines(SAMPLE, new_text)] == ["#define ENC1_TR 1"]
    assert parse_config(new_text).enc1_tr == 1


# ---------------- validate_output_name / generate_project ----------------

def test_validate_output_name_strips_and_accepts_plain_name():
    assert validate_output_name("  node1_robomas  ") == "node1_robomas"


@pytest.mark.parametrize("bad_name", ["", "   ", ".", "..", "a/b", "a\\b"])
def test_validate_output_name_rejects_bad_names(bad_name):
    with pytest.raises(ValueError):
        validate_output_name(bad_name)


def _make_template_project(root) -> str:
    template_dir = os.path.join(str(root), "template")
    os.makedirs(os.path.join(template_dir, "src"))
    os.makedirs(os.path.join(template_dir, ".pio", "build"))
    with open(os.path.join(template_dir, "src", "config.hpp"), "w", encoding="utf-8") as f:
        f.write(SAMPLE)
    with open(os.path.join(template_dir, "platformio.ini"), "w", encoding="utf-8") as f:
        f.write("[env:esp32-s3-devkitc-1]\n")
    with open(os.path.join(template_dir, ".pio", "build", "stale.bin"), "w") as f:
        f.write("stale build artifact")
    return template_dir


def test_generate_project_copies_tree_and_patches_only_config(tmp_path):
    template_dir = _make_template_project(tmp_path)
    output_root = os.path.join(str(tmp_path), "generated_firmware")

    cfg = parse_config(SAMPLE)
    cfg.device_id = 22
    cfg.mode = "CAN_HOST"

    output_dir = generate_project(template_dir, output_root, "my_node", cfg)

    assert output_dir == os.path.join(os.path.abspath(output_root), "my_node")
    # platformio.ini はそのままコピーされる
    with open(os.path.join(output_dir, "platformio.ini"), encoding="utf-8") as f:
        assert f.read() == "[env:esp32-s3-devkitc-1]\n"
    # .pio ビルドキャッシュはコピーされない
    assert not os.path.exists(os.path.join(output_dir, ".pio"))
    # config.hpp だけがパラメータ通りに書き換わっている
    with open(os.path.join(output_dir, "src", "config.hpp"), encoding="utf-8") as f:
        new_config = f.read()
    assert "#define DEVICE_ID 22" in new_config
    assert "#define MODE_CAN_HOST" in new_config
    # テンプレート自体は変更されない
    with open(os.path.join(template_dir, "src", "config.hpp"), encoding="utf-8") as f:
        assert f.read() == SAMPLE


def test_generate_project_overwrites_previous_output_cleanly(tmp_path):
    template_dir = _make_template_project(tmp_path)
    output_root = os.path.join(str(tmp_path), "generated_firmware")
    cfg = parse_config(SAMPLE)

    output_dir = generate_project(template_dir, output_root, "my_node", cfg)
    # 前回生成物に手動でファイルを置いても、再生成で消える(残骸を残さない)
    stray_path = os.path.join(output_dir, "stray_leftover.txt")
    with open(stray_path, "w") as f:
        f.write("leftover")

    generate_project(template_dir, output_root, "my_node", cfg)
    assert not os.path.exists(stray_path)


def test_generate_project_rejects_path_escaping_name(tmp_path):
    template_dir = _make_template_project(tmp_path)
    output_root = os.path.join(str(tmp_path), "generated_firmware")
    cfg = parse_config(SAMPLE)
    with pytest.raises(ValueError):
        generate_project(template_dir, output_root, "../escape", cfg)


def test_generate_project_rejects_missing_config_hpp(tmp_path):
    template_dir = os.path.join(str(tmp_path), "empty_template")
    os.makedirs(template_dir)
    output_root = os.path.join(str(tmp_path), "generated_firmware")
    cfg = parse_config(SAMPLE)
    with pytest.raises(ValueError):
        generate_project(template_dir, output_root, "my_node", cfg)


# ---------------- delete_project ----------------

def test_delete_project_removes_generated_directory(tmp_path):
    template_dir = _make_template_project(tmp_path)
    output_root = os.path.join(str(tmp_path), "generated_firmware")
    cfg = parse_config(SAMPLE)
    output_dir = generate_project(template_dir, output_root, "my_node", cfg)
    assert os.path.isdir(output_dir)

    delete_project(output_root, "my_node")

    assert not os.path.exists(output_dir)
    # 他は無事(output_root自体やテンプレートを巻き込まない)
    assert os.path.isdir(output_root)
    assert os.path.isdir(template_dir)


def test_delete_project_rejects_path_escaping_name(tmp_path):
    output_root = os.path.join(str(tmp_path), "generated_firmware")
    os.makedirs(output_root)
    with pytest.raises(ValueError):
        delete_project(output_root, "../escape")


def test_delete_project_rejects_missing_project(tmp_path):
    output_root = os.path.join(str(tmp_path), "generated_firmware")
    os.makedirs(output_root)
    with pytest.raises(ValueError):
        delete_project(output_root, "does_not_exist")
