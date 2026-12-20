#ifndef RESCUE_PROTOCOL_H
#define RESCUE_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

static constexpr uint8_t RESCUE_PROTO_SOF0 = 0xAAU;
static constexpr uint8_t RESCUE_PROTO_SOF1 = 0x55U;
static constexpr uint8_t RESCUE_PROTO_VERSION = 0x02U;
static constexpr uint8_t RESCUE_PROTO_HEADER_LEN = 6U;
static constexpr uint8_t RESCUE_PROTO_CRC_LEN = 2U;
static constexpr uint8_t RESCUE_PROTO_MAX_PAYLOAD = 64U;
static constexpr uint8_t RESCUE_PROTO_MAX_FRAME =
    RESCUE_PROTO_HEADER_LEN + RESCUE_PROTO_MAX_PAYLOAD + RESCUE_PROTO_CRC_LEN;

enum Enum_Rescue_Msg_Type : uint8_t
{
    RESCUE_MSG_HEARTBEAT = 0x01U,
    RESCUE_MSG_SET_CONFIG = 0x02U,
    RESCUE_MSG_VISION_STATE = 0x03U,
    RESCUE_MSG_BENCH_ACTUATOR = 0x04U,
    RESCUE_MSG_TELEMETRY = 0x81U,
};

enum Enum_Rescue_Team : uint8_t
{
    RESCUE_TEAM_UNSET = 0U,
    RESCUE_TEAM_RED = 1U,
    RESCUE_TEAM_BLUE = 2U,
};

enum Enum_Rescue_Run_Mode : uint8_t
{
    RESCUE_MODE_COMPETITION = 0U,
    RESCUE_MODE_BENCH_STRAIGHT = 1U,
};

enum Enum_Camera_View : uint8_t
{
    CAMERA_VIEW_TRANSITION = 0U,
    CAMERA_VIEW_FAR = 1U,
    CAMERA_VIEW_NEAR = 2U,
};

enum Enum_Target_Type : uint8_t
{
    TARGET_NONE = 0U,
    TARGET_GREEN_MATERIAL = 1U,
    TARGET_BLACK_CORE = 2U,
    TARGET_ORANGE_CASUALTY = 3U,
    TARGET_CYAN_HAZARD = 4U,
};

enum Enum_Bench_Servo_Cmd : uint8_t
{
    BENCH_SERVO_KEEP = 0U,
    BENCH_SERVO_POS_A = 1U, // Gate: OPEN, Pitch: FAR
    BENCH_SERVO_POS_B = 2U, // Gate: CLOSED, Pitch: NEAR
};

// Bitmask for Struct_Vision_State::flags
static constexpr uint16_t VIS_FLAG_TARGET_VALID = (1U << 0);
static constexpr uint16_t VIS_FLAG_HOME_VALID = (1U << 1);
static constexpr uint16_t VIS_FLAG_HOME_HALF_MATCH = (1U << 2);
static constexpr uint16_t VIS_FLAG_RAMP_VISIBLE = (1U << 3);
static constexpr uint16_t VIS_FLAG_CORRAL_SAFE = (1U << 4);
static constexpr uint16_t VIS_FLAG_SWEEP_CLEAR = (1U << 5);
static constexpr uint16_t VIS_FLAG_DROP_CONFIRMED = (1U << 6);
static constexpr uint16_t VIS_FLAG_OPPONENT_NEAR = (1U << 7);
static constexpr uint16_t VIS_FLAG_OPPONENT_ZONE_NEAR = (1U << 8);
static constexpr uint16_t VIS_FLAG_REAR_CLEAR = (1U << 9);
static constexpr uint16_t VIS_FLAG_MOTION_STALLED = (1U << 10);
static constexpr uint16_t VIS_FLAG_TARGET_HOOK_NEEDED = (1U << 10); // FAR-view: target needs left-hook single-block extraction (D_HOOK)
static constexpr uint16_t VIS_FLAG_DROP_PATH_CLEAR = (1U << 11);
static constexpr uint16_t VIS_FLAG_HOME_PLANNED = (1U << 12);
static constexpr uint16_t VIS_FLAG_GATE_OPEN_SETTLED_ACK = (1U << 12);
static constexpr uint16_t VIS_FLAG_HOME_RAW_RIGHT = (1U << 13);
static constexpr uint16_t VIS_FLAG_DROP_BASELINE_READY = (1U << 13);
static constexpr uint16_t VIS_FLAG_PRE_MATCH_GEN_SHIFT = 14U;
static constexpr uint16_t VIS_FLAG_PRE_MATCH_GEN_MASK = (3U << 14);
// Unified 2-bit non-zero settle-cycle generation (1..3): PRE_MATCH in FAR, GATE_CLOSE/GATE_OPEN in NEAR.
static constexpr uint16_t VIS_FLAG_SETTLE_GEN_SHIFT = 14U;
static constexpr uint16_t VIS_FLAG_SETTLE_GEN_MASK = (3U << 14);

// Bitmask for Struct_Rescue_Telemetry::status_flags
static constexpr uint16_t TEL_FLAG_CONFIG_LOCKED = (1U << 0);
static constexpr uint16_t TEL_FLAG_BATTERY_OK = (1U << 1);
static constexpr uint16_t TEL_FLAG_IMU_OK = (1U << 2);
static constexpr uint16_t TEL_FLAG_MOTORS_OK = (1U << 3);
static constexpr uint16_t TEL_FLAG_VISION_FRESH = (1U << 4);
static constexpr uint16_t TEL_FLAG_FIRST_GREEN_UNLOCKED = (1U << 5);
static constexpr uint16_t TEL_FLAG_GATE_CLOSED = (1U << 6);
static constexpr uint16_t TEL_FLAG_GATE_SETTLED = (1U << 7);
static constexpr uint16_t TEL_FLAG_CAMERA_NEAR = (1U << 8);
static constexpr uint16_t TEL_FLAG_CAMERA_SETTLED = (1U << 9);
static constexpr uint16_t TEL_FLAG_STALLED = (1U << 10);
static constexpr uint16_t TEL_FLAG_LINK_ALIVE = (1U << 11);
static constexpr uint16_t TEL_FLAG_CARRYING_CASUALTY = (1U << 12);
static constexpr uint16_t TEL_FLAG_DROP_PUSHING = (1U << 13);
static constexpr uint16_t TEL_FLAG_PRE_MATCH_GEN_SHIFT = 14U;
static constexpr uint16_t TEL_FLAG_PRE_MATCH_GEN_MASK = (3U << 14);
static constexpr uint16_t TEL_FLAG_SETTLE_GEN_SHIFT = 14U;
static constexpr uint16_t TEL_FLAG_SETTLE_GEN_MASK = (3U << 14);

// Bitmask for Struct_Rescue_Telemetry::fault_flags
static constexpr uint16_t FAULT_FLAG_BATTERY = (1U << 0);
static constexpr uint16_t FAULT_FLAG_MOTOR_TIMEOUT = (1U << 1);
static constexpr uint16_t FAULT_FLAG_IMU_TIMEOUT = (1U << 2);
static constexpr uint16_t FAULT_FLAG_CAN_TX = (1U << 3);
static constexpr uint16_t FAULT_FLAG_VISION_TIMEOUT = (1U << 4);
static constexpr uint16_t FAULT_FLAG_SERVO = (1U << 5);
static constexpr uint16_t FAULT_FLAG_UART_RX = (1U << 6);

static constexpr uint8_t RESCUE_PAYLOAD_LEN_HEARTBEAT = 8U;
static constexpr uint8_t RESCUE_PAYLOAD_LEN_SET_CONFIG = 4U;
static constexpr uint8_t RESCUE_PAYLOAD_LEN_VISION_STATE = 20U;
static constexpr uint8_t RESCUE_PAYLOAD_LEN_BENCH_ACTUATOR = 4U;
static constexpr uint8_t RESCUE_PAYLOAD_LEN_TELEMETRY_V2_LEGACY = 28U;
static constexpr uint8_t RESCUE_PAYLOAD_LEN_TELEMETRY_V2_STEP = 36U;
static constexpr uint8_t RESCUE_PAYLOAD_LEN_TELEMETRY = 46U;

// Semantic execution step inside Class_Rescue_Mission::Update() for live telemetry & timeline diagnostics.
enum Enum_Mission_Step_Code : uint8_t
{
    MISSION_STEP_NONE = 0U,
    MISSION_STEP_HOLD_STANDSTILL_GATE = 1U,
    MISSION_STEP_HOLD_VISION_STALE = 2U,
    MISSION_STEP_PRE_BENCH_IDLE = 3U,
    MISSION_STEP_PRE_WAIT_SERVO = 4U,
    MISSION_STEP_PRE_WAIT_FAR_FRAME = 5U,
    MISSION_STEP_PRE_WAIT_TEAM = 6U,
    MISSION_STEP_PRE_READY = 7U,
    MISSION_STEP_BENCH_RUNNING = 8U,
    MISSION_STEP_LAUNCH_CROSSING = 9U,
    MISSION_STEP_SEARCH_WAIT_FAR = 10U,
    MISSION_STEP_SEARCH_SCAN = 11U,
    MISSION_STEP_APPROACH_WAIT_FAR = 12U,
    MISSION_STEP_APPROACH_LOST_HOLD = 13U,
    MISSION_STEP_APPROACH_ALIGN = 14U,
    MISSION_STEP_APPROACH_ADVANCE = 15U,
    MISSION_STEP_INSPECT_CREEP = 16U,
    MISSION_STEP_INSPECT_WAIT_SETTLE = 17U,
    MISSION_STEP_INSPECT_WAIT_NEAR = 18U,
    MISSION_STEP_INSPECT_CONFIRM = 19U,
    MISSION_STEP_SEPARATE_OPEN_WAIT = 20U,
    MISSION_STEP_SEPARATE_BACKOUT = 21U,
    MISSION_STEP_SEPARATE_STANDSTILL = 22U,
    MISSION_STEP_SEPARATE_TURN = 23U,
    MISSION_STEP_FIND_HOME_WAIT_FAR = 24U,
    MISSION_STEP_FIND_HOME_SCAN = 25U,
    MISSION_STEP_APPROACH_HOME_WAIT_FAR = 26U,
    MISSION_STEP_APPROACH_HOME_LOST_HOLD = 27U,
    MISSION_STEP_APPROACH_HOME_ALIGN = 28U,
    MISSION_STEP_APPROACH_HOME_ADVANCE = 29U,
    MISSION_STEP_DROP_PRECHECK_WAIT = 30U,
    MISSION_STEP_DROP_PRECHECK_WAIT_NEAR = 31U,
    MISSION_STEP_DROP_PRECHECK_VERIFY = 32U,
    MISSION_STEP_DROP_PRECHECK_BLOCKED = 33U,
    MISSION_STEP_DROP_PRECHECK_EMPTY = 34U,
    MISSION_STEP_DROP_PRECHECK_EXCESS = 35U,
    MISSION_STEP_DROP_PUSHING = 36U,
    MISSION_STEP_DROP_OPEN_WAIT = 37U,
    MISSION_STEP_DROP_BACKOUT = 38U,
    MISSION_STEP_DROP_VERIFY_WAIT = 39U,
    MISSION_STEP_DROP_VERIFY_CLEAR = 40U,
    MISSION_STEP_DROP_VERIFY_RESIDUAL = 41U,
    MISSION_STEP_DROP_TURN_AWAY = 42U,
    MISSION_STEP_ESCAPE_STOP_WAIT = 43U,
    MISSION_STEP_ESCAPE_REVERSE = 44U,
    MISSION_STEP_ESCAPE_STANDSTILL = 45U,
    MISSION_STEP_ESCAPE_TURN = 46U,
    MISSION_STEP_ESCAPE_DETOUR_ARC = 47U,
    MISSION_STEP_ESCAPE_REPOS_FWD = 48U,
    MISSION_STEP_MATCH_FINISHED = 49U,
    MISSION_STEP_FAULT_STOP = 50U,
    MISSION_STEP_INSPECT_HOOK_SEAT = 51U,
    MISSION_STEP_INSPECT_HOOK_PULL = 52U,
    MISSION_STEP_INSPECT_HOOK_STOP = 53U,
    MISSION_STEP_SEPARATE_SWEEP_CLOSE = 54U,
    MISSION_STEP_SEPARATE_SWEEP_TURN = 55U,
    MISSION_STEP_SEPARATE_SWEEP_RETREAT = 56U,
    MISSION_STEP_SEPARATE_SWEEP_STANDSTILL = 57U,
};

struct Struct_Rescue_Frame
{
    uint8_t msg_type = 0U;
    uint8_t seq = 0U;
    uint8_t payload_len = 0U;
    uint8_t payload[RESCUE_PROTO_MAX_PAYLOAD] = {};
};

struct Struct_Vision_Heartbeat
{
    uint32_t vision_uptime_ms = 0U;
    uint8_t camera_ok = 0U;
    uint8_t ui_state = 0U;
    uint16_t reserved = 0U;
};

struct Struct_Match_Config_Cmd
{
    uint8_t team = RESCUE_TEAM_UNSET;
    uint8_t start_zone = 0U;
    uint8_t run_mode = RESCUE_MODE_COMPETITION;
    uint8_t max_materials_per_trip = 1U;
};

struct Struct_Vision_State
{
    uint16_t frame_seq = 0U;
    uint8_t camera_view = CAMERA_VIEW_TRANSITION;
    uint8_t target_type = TARGET_NONE;
    uint16_t flags = 0U;
    int16_t target_err_x_mrad = 0;
    uint16_t target_bottom_y = 0U; // Selected target box bottom edge y2 in pixels (0 = none, larger = closer)
    int16_t home_err_x_mrad = 0;
    uint16_t home_bottom_y = 0U; // Own safe-zone/ramp bottom edge y2 in pixels (0 = none, larger = closer)
    uint8_t corral_green_cnt = 0U;
    uint8_t corral_black_cnt = 0U;
    uint8_t corral_orange_cnt = 0U;
    uint8_t corral_cyan_cnt = 0U;
    uint8_t corral_unknown_cnt = 0U;
    uint8_t confidence = 0U;
};

struct Struct_Bench_Actuator_Cmd
{
    uint8_t gate_cmd = BENCH_SERVO_KEEP;
    uint8_t pitch_cmd = BENCH_SERVO_KEEP;
    uint16_t reserved = 0U;
};

struct Struct_Rescue_Telemetry
{
    uint32_t uptime_ms = 0U;
    uint32_t match_elapsed_ms = 0U;
    uint8_t mission_state = 0U;
    uint8_t team = RESCUE_TEAM_UNSET;
    uint8_t start_zone = 0U;
    uint8_t run_mode = RESCUE_MODE_COMPETITION;
    uint16_t status_flags = 0U;
    uint16_t fault_flags = 0U;
    uint16_t battery_mv = 0U;
    int16_t yaw_cdeg = 0;
    int16_t vx_mm_s = 0;
    int16_t omega_mrad_s = 0;
    uint8_t delivered_green = 0U;
    uint8_t delivered_black = 0U;
    uint8_t delivered_orange = 0U;
    uint8_t max_materials_per_trip = 1U;
    uint8_t mission_sub_phase = 0U;
    uint8_t mission_step_code = MISSION_STEP_NONE;
    uint8_t drive_action = 0U;
    uint8_t step_progress = 0U;
    uint8_t drop_repush_count = 0U;
    uint8_t drop_recovery_mode = 0U;
    uint16_t pitch_target_us = 0U;
    int16_t cmd_vx_mm_s = 0;
    int16_t cmd_omega_mrad_s = 0;
    int16_t imu_yaw_rate_mrad_s = 0;
    uint16_t max_motor_torque_mNm = 0U;
    uint16_t stall_counter_ms = 0U;
};

uint16_t Rescue_CRC16_CCITT(const uint8_t *data, size_t length);

size_t Rescue_Build_Frame(uint8_t msg_type, uint8_t seq, const uint8_t *payload,
                          uint8_t payload_len, uint8_t *out_buf, size_t out_capacity);

bool Rescue_Decode_Heartbeat(const Struct_Rescue_Frame &frame, Struct_Vision_Heartbeat &out);
bool Rescue_Decode_Set_Config(const Struct_Rescue_Frame &frame, Struct_Match_Config_Cmd &out);
bool Rescue_Decode_Vision_State(const Struct_Rescue_Frame &frame, Struct_Vision_State &out);
bool Rescue_Decode_Bench_Actuator(const Struct_Rescue_Frame &frame, Struct_Bench_Actuator_Cmd &out);

size_t Rescue_Encode_Heartbeat(uint8_t seq, const Struct_Vision_Heartbeat &msg,
                               uint8_t *out_buf, size_t out_capacity);
size_t Rescue_Encode_Set_Config(uint8_t seq, const Struct_Match_Config_Cmd &msg,
                                uint8_t *out_buf, size_t out_capacity);
size_t Rescue_Encode_Vision_State(uint8_t seq, const Struct_Vision_State &msg,
                                  uint8_t *out_buf, size_t out_capacity);
size_t Rescue_Encode_Bench_Actuator(uint8_t seq, const Struct_Bench_Actuator_Cmd &msg,
                                    uint8_t *out_buf, size_t out_capacity);
size_t Rescue_Encode_Telemetry(uint8_t seq, const Struct_Rescue_Telemetry &msg,
                               uint8_t *out_buf, size_t out_capacity);
bool Rescue_Decode_Telemetry(const Struct_Rescue_Frame &frame, Struct_Rescue_Telemetry &out);

// Byte-stream frame parser with resynchronization on corrupted headers or bad CRC.
class Class_Rescue_Protocol_Parser
{
public:
    void Reset();
    bool Feed_Byte(uint8_t byte, Struct_Rescue_Frame &out_frame);
    // Drain any complete frame already buffered inside the parser after resynchronization,
    // without waiting for another incoming byte.
    bool Poll_Buffered_Frame(Struct_Rescue_Frame &out_frame);

    uint32_t Get_Valid_Frame_Count() const { return Valid_Frames; }
    uint32_t Get_Bad_Crc_Count() const { return Bad_Crc_Frames; }

private:
    bool Try_Shift_And_Resync();

    uint8_t Buffer[RESCUE_PROTO_MAX_FRAME] = {};
    uint8_t Count = 0U;
    uint8_t Expected_Total = 0U;
    uint32_t Valid_Frames = 0U;
    uint32_t Bad_Crc_Frames = 0U;
};

#endif
