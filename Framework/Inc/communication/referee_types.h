/**
 * @file communication/referee_types.h
 * @brief RoboMaster 2027 通信协议 V1.0.0 的串口载荷定义。
 * @details 原文见 docs/RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0（20261029）.pdf；采用 STM32 小端、GCC/ArmClang
 * packed 位域布局。 原文 _packed 改为结构体后的 __attribute__((packed))；原文重复 reserved 按出现顺序编号；数组 x
 * 按协议上限展开；robot_custom_ data_t 合并空格。 graphic_data_struct_t 使用协议图形定义 interaction_figure_t；字段
 * grapic_data_struct 保留原拼写。 变长载荷的有效字节数由接收回调提供，不能用 sizeof 作为实际发送长度。
 */
#ifndef RMCB_REFEREE_TYPES_H_
#define RMCB_REFEREE_TYPES_H_
#include <stdint.h>

/** 0x0301 内容数据段上限，单位字节。 */
#define REFEREE_INTERACTION_DATA_MAX_SIZE 112U

/** 协议命令 0x0001，载荷容量 11 字节。 */
#define REFEREE_CMD_GAME_STATUS 0x0001U

/** 比赛状态，0x0001。 */
typedef struct __attribute__((packed)) {
  uint8_t game_type : 4;      /**< 赛事类型，取值见协议表 1-6。 */
  uint8_t game_progress : 4;  /**< 阶段：0 未开始，1 准备，2 自检，3 倒计时，4 比赛中，5 结算。 */
  uint16_t stage_remain_time; /**< 当前阶段剩余秒数。 */
  uint64_t SyncTimeStamp;     /**< UNIX 时间，正确连接裁判系统 NTP 服务器后生效。 */
} game_status_t;

/** 协议命令 0x0002，载荷容量 1 字节。 */
#define REFEREE_CMD_GAME_RESULT 0x0002U

/** 比赛结果，0x0002。 */
typedef struct __attribute__((packed)) {
  uint8_t winner; /**< 0 平局，1 红方胜利，2 蓝方胜利。 */
} game_result_t;

/** 协议命令 0x0003，载荷容量 24 字节。 */
#define REFEREE_CMD_GAME_ROBOT_HP 0x0003U

/** 血量与控制度，0x0003；未上场或被罚下的机器人血量为 0。 */
typedef struct __attribute__((packed)) {
  uint16_t ally_1_robot_HP;      /**< 己方 1 号重装机器人血量。 */
  uint16_t reserved;             /**< 保留位。 */
  uint16_t ally_3_robot_HP;      /**< 己方 3 号步兵血量。 */
  uint16_t ally_4_robot_HP;      /**< 己方 4 号步兵血量。 */
  int16_t damage_difference;     /**< 己方与对方全队总伤害之差。 */
  uint16_t ally_7_robot_HP;      /**< 己方哨兵血量。 */
  uint16_t outpost_R_HP;         /**< R 前哨血量。 */
  uint16_t ally_base_HP;         /**< 己方基地血量。 */
  uint16_t outpost_B_HP;         /**< B 前哨血量。 */
  uint16_t enemy_base_HP;        /**< 对方基地血量。 */
  uint16_t ally_control_degree;  /**< 己方累计控制度。 */
  uint16_t enemy_control_degree; /**< 对方累计控制度。 */
} game_robot_HP_t;

/** 协议命令 0x0101，载荷容量 8 字节。 */
#define REFEREE_CMD_EVENT_DATA 0x0101U

/** 场地事件位图，0x0101。 */
typedef struct __attribute__((packed)) {
  uint32_t event_data;   /**< 场地激活状态等位域，位分配见协议表 1-9 字节偏移 0。 */
  uint32_t event_data_2; /**< 场地事件扩展位域，位分配见协议表 1-9 字节偏移 4。 */
} event_data_t;

/** 协议命令 0x0104，载荷容量 3 字节。 */
#define REFEREE_CMD_WARNING 0x0104U

/** 己方最近判罚，0x0104。 */
typedef struct __attribute__((packed)) {
  uint8_t level;              /**< 1 双方黄牌，2 黄牌，3 红牌，4 判负。 */
  uint8_t offending_robot_id; /**< 违规机器人 ID；判负或双方黄牌时为 0。 */
  uint8_t count;              /**< 该机器人对应判罚等级的累计次数。 */
} referee_warning_t;

/** 协议命令 0x0105，载荷容量 3 字节。 */
#define REFEREE_CMD_DART_INFO 0x0105U

/** 飞镖发射信息，0x0105。 */
typedef struct __attribute__((packed)) {
  uint8_t dart_remaining_time; /**< 己方飞镖发射剩余秒数。 */
  uint16_t dart_info;          /**< 最近命中目标、命中次数及选定目标位域，见协议表 1-11。 */
} dart_info_t;

/** 协议命令 0x0201，载荷容量 17 字节。 */
#define REFEREE_CMD_ROBOT_STATUS 0x0201U

/** 本机器人性能与电源状态，0x0201。 */
typedef struct __attribute__((packed)) {
  uint8_t robot_id;                            /**< 机器人协议 ID。 */
  uint8_t robot_level;                         /**< 机器人等级。 */
  uint16_t current_HP;                         /**< 当前血量。 */
  uint16_t maximum_HP;                         /**< 血量上限。 */
  uint16_t shooter_barrel_cooling_value;       /**< 发射机构枪口热量每秒冷却值。 */
  uint16_t shooter_barrel_heat_limit;          /**< 发射机构枪口热量上限。 */
  uint16_t chassis_power_limit;                /**< 底盘功率上限，W。 */
  float bullet_speed_limit;                    /**< 弹丸初速度上限，m/s。 */
  uint8_t power_management_gimbal_output : 1;  /**< 云台输出，1 接通、0 断开。 */
  uint8_t power_management_chassis_output : 1; /**< 底盘输出，1 接通、0 断开。 */
  uint8_t power_management_shooter_output : 1; /**< 发射机构输出，1 接通、0 断开。 */
} robot_status_t;

/** 协议命令 0x0202，载荷容量 14 字节。 */
#define REFEREE_CMD_POWER_HEAT_DATA 0x0202U

/** 缓冲能量与枪口热量，0x0202。 */
typedef struct __attribute__((packed)) {
  uint16_t reserved_1;               /**< 保留位。 */
  uint16_t reserved_2;               /**< 保留位。 */
  float reserved_3;                  /**< 保留位。 */
  uint16_t buffer_energy;            /**< 缓冲能量，J。 */
  uint16_t shooter_17mm_barrel_heat; /**< 17 mm 发射机构射击热量。 */
  uint16_t shooter_42mm_barrel_heat; /**< 42 mm 发射机构射击热量。 */
} power_heat_data_t;

/** 协议命令 0x0203，载荷容量 12 字节。 */
#define REFEREE_CMD_GAME_ROBOT_POS 0x0203U

/** 本机器人位置，0x0203。 */
typedef struct __attribute__((packed)) {
  float x;     /**< 位置 x，m。 */
  float y;     /**< 位置 y，m。 */
  float angle; /**< 测速模块朝向，度；正北为 0。 */
} robot_pos_t;

/** 协议命令 0x0204，载荷容量 7 字节。 */
#define REFEREE_CMD_BUFF 0x0204U

/** 机器人增益，0x0204。 */
typedef struct __attribute__((packed)) {
  uint8_t recovery_buff;      /**< 每秒回血占血量上限的百分比。 */
  uint16_t cooling_buff;      /**< 热量冷却增益的直接值，单位每秒。 */
  uint8_t defence_buff;       /**< 防御增益百分比。 */
  uint8_t vulnerability_buff; /**< 负防御增益百分比。 */
  uint16_t attack_buff;       /**< 攻击增益百分比。 */
} buff_t;

/** 协议命令 0x0206，载荷容量 7 字节。 */
#define REFEREE_CMD_ROBOT_HURT 0x0206U

/** 本地判定受伤事件，0x0206；实际伤害以服务器判定为准。 */
typedef struct __attribute__((packed)) {
  uint8_t armor_id : 4;            /**< 装甲或测速模块 ID；其他扣血原因时为 0。 */
  uint8_t HP_deduction_reason : 4; /**< 0 弹丸攻击，1 装甲离线，2 超级电容管理模块离线，5 撞击。 */
  uint16_t hit_sequence;           /**< 每次命中递增的事件序号。 */
  int16_t hit_position_x;          /**< 命中位置 x，mm，检测面左下角为原点，向右为正。 */
  int16_t hit_position_y;          /**< 命中位置 y，mm，检测面左下角为原点，向上为正。 */
} hurt_data_t;

/** 协议命令 0x0207，载荷容量 7 字节。 */
#define REFEREE_CMD_SHOOT_DATA 0x0207U

/** 实时射击数据，0x0207。 */
typedef struct __attribute__((packed)) {
  uint8_t bullet_type;         /**< 弹丸类型，1 为 17 mm，2 为 42 mm。 */
  uint8_t shooter_number;      /**< 发射机构编号，见协议表 1-17。 */
  uint8_t launching_frequency; /**< 弹丸发射频率，Hz。 */
  float initial_speed;         /**< 弹丸初速度，m/s。 */
} shoot_data_t;

/** 协议命令 0x0208，载荷容量 8 字节。 */
#define REFEREE_CMD_PROJECTILE_ALLOWANCE 0x0208U

/** 允许发弹量及金币，0x0208。 */
typedef struct __attribute__((packed)) {
  uint16_t projectile_allowance_17mm;     /**< 自身 17 mm 允许发弹量。 */
  uint16_t projectile_allowance_42mm;     /**< 自身 42 mm 允许发弹量。 */
  uint16_t remaining_gold_coin;           /**< 剩余金币数。 */
  uint16_t projectile_allowance_fortress; /**< 堡垒提供的储备允许发弹量。 */
} projectile_allowance_t;

/** 协议命令 0x0209，载荷容量 6 字节。 */
#define REFEREE_CMD_RFID_STATUS 0x0209U

/** RFID 状态位图，0x0209。 */
typedef struct __attribute__((packed)) {
  uint32_t rfid_status;   /**< RFID 检测状态，位分配见协议表 1-19 字节偏移 0。 */
  uint16_t rfid_status_2; /**< RFID 扩展检测状态，位分配见协议表 1-19 字节偏移 4。 */
} rfid_status_t;

/** 协议命令 0x020A，载荷容量 6 字节。 */
#define REFEREE_CMD_DART_CLIENT_CMD 0x020AU

/** 飞镖选手端状态，0x020A。 */
typedef struct __attribute__((packed)) {
  uint8_t dart_launch_opening_status; /**< 0 开启，1 关闭，2 开启或关闭中。 */
  uint8_t reserved;                   /**< 保留位。 */
  uint16_t target_change_time;        /**< 切换目标时的比赛剩余秒数，无切换时为 0。 */
  uint16_t latest_launch_cmd_time;    /**< 最后一次确认发射时的比赛剩余秒数，初始为 0。 */
} dart_client_cmd_t;

/** 协议命令 0x020B，载荷容量 40 字节。 */
#define REFEREE_CMD_GROUND_ROBOT_POSITION 0x020BU

/** 己方地面机器人位置，0x020B；坐标单位 m。 */
typedef struct __attribute__((packed)) {
  float heavyengineer_x; /**< 重装机器人 x。 */
  float heavyengineer_y; /**< 重装机器人 y。 */
  float reserved_1;      /**< 保留位。 */
  float reserved_2;      /**< 保留位。 */
  float standard_3_x;    /**< 3 号步兵 x。 */
  float standard_3_y;    /**< 3 号步兵 y。 */
  float standard_4_x;    /**< 4 号步兵 x。 */
  float standard_4_y;    /**< 4 号步兵 y。 */
  float reserved_3;      /**< 保留位。 */
  float reserved_4;      /**< 保留位。 */
} ground_robot_position_t;

/** 协议命令 0x020C，载荷容量 2 字节。 */
#define REFEREE_CMD_RADAR_MARK_DATA 0x020CU

/** 雷达标记状态，0x020C。 */
typedef struct __attribute__((packed)) {
  uint16_t mark_progress; /**< 对方易伤和己方特殊标识位图，位分配见协议表 1-22。 */
} radar_mark_data_t;

/** 协议命令 0x020D，载荷容量 14 字节。 */
#define REFEREE_CMD_SENTRY_INFO 0x020DU

/** 哨兵自主决策状态，0x020D。 */
typedef struct __attribute__((packed)) {
  uint32_t sentry_info;   /**< 兑换允许发弹量、远程兑换次数及复活状态位域，见协议表 1-23。 */
  uint16_t sentry_info_2; /**< 脱战、可兑换发弹量、姿态及能量机关状态位域，见协议表 1-23。 */
  uint64_t sentry_info_3; /**< 各姿态剩余持续秒数，每项 8 位；位 24..31、56..63 保留。 */
} sentry_info_t;

/** 协议命令 0x020E，载荷容量 8 字节。 */
#define REFEREE_CMD_RADAR_INFO 0x020EU

/** 雷达自主决策状态，0x020E。 */
typedef struct __attribute__((packed)) {
  uint8_t radar_info;        /**< 双倍易伤、加密等级及密钥修改许可位域，见协议表 1-24。 */
  uint8_t radar_info_2;      /**< 位 0 为加固区域生效状态，位 1..3 为剩余加固机会。 */
  uint16_t fortify_center_x; /**< 生效加固区域圆心 x，mm。 */
  uint16_t fortify_center_y; /**< 生效加固区域圆心 y，mm。 */
  uint16_t fortify_radius;   /**< 生效加固区域半径，mm。 */
} radar_info_t;

/** 协议命令 0x0301，载荷容量 118 字节。 */
#define REFEREE_CMD_INTERACTION 0x0301U

/** 机器人交互载荷，0x0301；有效长度为 6 字节头部加内容长度。 */
typedef struct __attribute__((packed)) {
  uint16_t data_cmd_id;   /**< 交互子命令 ID。 */
  uint16_t sender_id;     /**< 发送方协议 ID，须与自身匹配。 */
  uint16_t receiver_id;   /**< 接收方机器人或选手端协议 ID。 */
  uint8_t user_data[112]; /**< 内容容量 112 字节，实际长度由回调载荷长度减 6 得到。 */
} robot_interaction_data_t;

/** 0x0301 的 data_cmd_id，载荷为 interaction_layer_delete_t。 */
#define REFEREE_INTERACTION_LAYER_DELETE 0x0100U

/** 选手端图层删除，交互子命令 0x0100。 */
typedef struct __attribute__((packed)) {
  uint8_t delete_type; /**< 0 空操作，1 删除指定图层，2 删除所有图层。 */
  uint8_t layer;       /**< 指定图层，范围 0..9。 */
} interaction_layer_delete_t;

/** 0x0301 的 data_cmd_id，载荷为 interaction_figure_t。 */
#define REFEREE_INTERACTION_FIGURE 0x0101U

/** 图形配置，交互子命令 0x0101；屏幕左下角为 (0,0)，右上角为 (1920,1080)。 */
typedef struct __attribute__((packed)) {
  uint8_t figure_name[3];    /**< 图形标识，用于后续修改和删除。 */
  uint32_t operate_tpye : 3; /**< 0 空操作，1 增加，2 修改，3 删除。 */
  uint32_t figure_tpye : 3;  /**< 0 直线，1 矩形，2 圆，3 椭圆，4 圆弧，5 浮点数，6 整数，7 字符。 */
  uint32_t layer : 4;        /**< 图层，范围 0..9。 */
  uint32_t color : 4;        /**< 颜色编码，见协议表 1-27。 */
  uint32_t details_a : 9;    /**< 圆弧起始角度或字体大小，见表 1-28。 */
  uint32_t details_b : 9;    /**< 圆弧终止角度或字符长度，见表 1-28。 */
  uint32_t width : 10;       /**< 线宽；建议字体大小与线宽比例为 10:1。 */
  uint32_t start_x : 11;     /**< 起点或圆心 x 坐标。 */
  uint32_t start_y : 11;     /**< 起点或圆心 y 坐标。 */
  uint32_t details_c : 10;   /**< 圆半径或数值低 10 位，见表 1-28。 */
  uint32_t details_d : 11;   /**< 终点 x、x 半轴或数值中间 11 位，见表 1-28。 */
  uint32_t details_e : 11;   /**< 终点 y、y 半轴或数值高 11 位，见表 1-28。 */
} interaction_figure_t;

/** 0x0301 的 data_cmd_id，载荷为 interaction_figure_2_t。 */
#define REFEREE_INTERACTION_FIGURE_2 0x0102U

/** 绘制两个图形，交互子命令 0x0102。 */
typedef struct __attribute__((packed)) {
  interaction_figure_t interaction_figure[2]; /**< 两个连续的 15 字节图形配置。 */
} interaction_figure_2_t;

/** 0x0301 的 data_cmd_id，载荷为 interaction_figure_3_t。 */
#define REFEREE_INTERACTION_FIGURE_3 0x0103U

/** 绘制五个图形，交互子命令 0x0103。 */
typedef struct __attribute__((packed)) {
  interaction_figure_t interaction_figure[5]; /**< 五个连续的 15 字节图形配置。 */
} interaction_figure_3_t;

/** 0x0301 的 data_cmd_id，载荷为 interaction_figure_4_t。 */
#define REFEREE_INTERACTION_FIGURE_4 0x0104U

/** 绘制七个图形，交互子命令 0x0104。 */
typedef struct __attribute__((packed)) {
  interaction_figure_t interaction_figure[7]; /**< 七个连续的 15 字节图形配置。 */
} interaction_figure_4_t;

/** 原文字符图形引用的图形配置类型别名。 */
typedef interaction_figure_t graphic_data_struct_t;

/** 0x0301 的 data_cmd_id，载荷为 ext_client_custom_character_t。 */
#define REFEREE_INTERACTION_CHARACTER 0x0110U

/** 字符图形，交互子命令 0x0110。 */
typedef struct __attribute__((packed)) {
  graphic_data_struct_t grapic_data_struct; /**< 字符图形配置，字符长度通过 details_b 指定。 */
  uint8_t data[30];                         /**< 字符数据，最多 30 字节。 */
} ext_client_custom_character_t;

/** 0x0301 的 data_cmd_id，载荷为 sentry_cmd_t。 */
#define REFEREE_INTERACTION_SENTRY_CMD 0x0120U

/** 哨兵自主决策指令，交互子命令 0x0120。 */
typedef struct __attribute__((packed)) {
  uint32_t sentry_cmd; /**< 复活、兑换及姿态请求位域，位分配与递增约束见协议表 1-33。 */
} sentry_cmd_t;

/** 0x0301 的 data_cmd_id，载荷为 radar_cmd_t。 */
#define REFEREE_INTERACTION_RADAR_CMD 0x0121U

/** 雷达自主决策指令，交互子命令 0x0121。 */
typedef struct __attribute__((packed)) {
  uint8_t radar_cmd;         /**< 双倍易伤请求计数，从 0 开始，每次只能递增 1。 */
  uint8_t password_cmd;      /**< 1 更新己方密钥，2 验证破解的对方密钥。 */
  uint8_t password_1;        /**< 密钥第 1 个 ASCII 字母或数字。 */
  uint8_t password_2;        /**< 密钥第 2 个 ASCII 字母或数字。 */
  uint8_t password_3;        /**< 密钥第 3 个 ASCII 字母或数字。 */
  uint8_t password_4;        /**< 密钥第 4 个 ASCII 字母或数字。 */
  uint8_t password_5;        /**< 密钥第 5 个 ASCII 字母或数字。 */
  uint8_t password_6;        /**< 密钥第 6 个 ASCII 字母或数字。 */
  uint8_t armor_fortify_cmd; /**< 装甲加固请求计数，从 0 开始，每次只能递增 1。 */
  uint16_t fortify_center_x; /**< 请求加固区域圆心 x，mm。 */
  uint16_t fortify_center_y; /**< 请求加固区域圆心 y，mm。 */
} radar_cmd_t;

/** 协议命令 0x0303，载荷容量 12 字节。 */
#define REFEREE_CMD_MAP_COMMAND 0x0303U

/** 选手端小地图交互，0x0303。 */
typedef struct __attribute__((packed)) {
  float target_position_x; /**< 目标位置 x，m，发送机器人 ID 时为 0。 */
  float target_position_y; /**< 目标位置 y，m，发送机器人 ID 时为 0。 */
  uint8_t cmd_keyboard;    /**< 云台手按下的键盘通用键值，无按键时为 0。 */
  uint8_t target_robot_id; /**< 对方机器人 ID，发送坐标数据时为 0。 */
  uint16_t cmd_source;     /**< 指令来源 ID。 */
} map_command_t;

/** 协议命令 0x0305，载荷容量 48 字节。 */
#define REFEREE_CMD_MAP_ROBOT_DATA 0x0305U

/** 双方机器人位置标记，0x0305；坐标单位 cm。 */
typedef struct __attribute__((packed)) {
  uint16_t opponent_heavyengineer_position_x; /**< 对方重装机器人 x 坐标，cm。 */
  uint16_t opponent_heavyengineer_position_y; /**< 对方重装机器人 y 坐标，cm。 */
  uint16_t reserved_1;                        /**< 保留位。 */
  uint16_t reserved_2;                        /**< 保留位。 */
  uint16_t opponent_infantry_3_position_x;    /**< 对方3 号步兵 x 坐标，cm。 */
  uint16_t opponent_infantry_3_position_y;    /**< 对方3 号步兵 y 坐标，cm。 */
  uint16_t opponent_infantry_4_position_x;    /**< 对方4 号步兵 x 坐标，cm。 */
  uint16_t opponent_infantry_4_position_y;    /**< 对方4 号步兵 y 坐标，cm。 */
  uint16_t reserved_3;                        /**< 保留位。 */
  uint16_t reserved_4;                        /**< 保留位。 */
  uint16_t opponent_sentry_position_x;        /**< 对方哨兵 x 坐标，cm。 */
  uint16_t opponent_sentry_position_y;        /**< 对方哨兵 y 坐标，cm。 */
  uint16_t ally_heavy_position_x;             /**< 己方重装机器人 x 坐标，cm。 */
  uint16_t ally_heavy_position_y;             /**< 己方重装机器人 y 坐标，cm。 */
  uint16_t reserved_5;                        /**< 保留位。 */
  uint16_t reserved_6;                        /**< 保留位。 */
  uint16_t ally_infantry_3_position_x;        /**< 己方3 号步兵 x 坐标，cm。 */
  uint16_t ally_infantry_3_position_y;        /**< 己方3 号步兵 y 坐标，cm。 */
  uint16_t ally_infantry_4_position_x;        /**< 己方4 号步兵 x 坐标，cm。 */
  uint16_t ally_infantry_4_position_y;        /**< 己方4 号步兵 y 坐标，cm。 */
  uint16_t reserved_7;                        /**< 保留位。 */
  uint16_t reserved_8;                        /**< 保留位。 */
  uint16_t ally_sentry_position_x;            /**< 己方哨兵 x 坐标，cm。 */
  uint16_t ally_sentry_position_y;            /**< 己方哨兵 y 坐标，cm。 */
} map_robot_data_t;

/** 协议命令 0x0307，载荷容量 105 字节。 */
#define REFEREE_CMD_MAP_PATH 0x0307U

/** 路径绘制，0x0307。 */
typedef struct __attribute__((packed)) {
  uint8_t intention;         /**< 1 到目标点攻击，2 到目标点防守，3 移动到目标点。 */
  uint16_t start_position_x; /**< 路径起点 x，dm。 */
  uint16_t start_position_y; /**< 路径起点 y，dm。 */
  int8_t delta_x[49];        /**< 相邻路径点 x 增量，dm，与 delta_y 逐项配对。 */
  int8_t delta_y[49];        /**< 相邻路径点 y 增量，dm，与 delta_x 逐项配对。 */
  uint16_t sender_id;        /**< 发送方协议 ID，须与自身匹配。 */
} map_data_t;

/** 协议命令 0x0308，载荷容量 34 字节。 */
#define REFEREE_CMD_CUSTOM_MESSAGE 0x0308U

/** 选手端自定义消息，0x0308。 */
typedef struct __attribute__((packed)) {
  uint16_t sender_id;    /**< 发送方协议 ID。 */
  uint16_t receiver_id;  /**< 己方接收选手端协议 ID。 */
  uint8_t user_data[30]; /**< UTF-16 编码字符，共 30 字节；注意协议字节序。 */
} custom_info_t;

/** 协议命令 0x0310，载荷容量 300 字节。 */
#define REFEREE_CMD_ROBOT_CUSTOM_DATA_2 0x0310U

/** 机器人向自定义终端发送的数据，0x0310。 */
typedef struct __attribute__((packed)) {
  uint8_t data[300]; /**< 容量 300 字节，有效长度由接收回调提供。 */
} robot_custom_data_2_t;

/** 协议命令 0x0311，载荷容量 60 字节。 */
#define REFEREE_CMD_ROBOT_CUSTOM_DATA 0x0311U

/** 自定义终端向机器人发送的数据，0x0311。 */
typedef struct __attribute__((packed)) {
  uint8_t data[60]; /**< 容量 60 字节，有效长度由接收回调提供。 */
} robot_custom_data_t;

/** 协议命令 0x0A01，载荷容量 24 字节。 */
#define REFEREE_CMD_RADAR_POSITION 0x0A01U
/** 协议命令 0x0A02，载荷容量 12 字节。 */
#define REFEREE_CMD_RADAR_HP 0x0A02U
/** 协议命令 0x0A03，载荷容量 10 字节。 */
#define REFEREE_CMD_RADAR_PROJECTILE 0x0A03U
/** 协议命令 0x0A04，载荷容量 12 字节。 */
#define REFEREE_CMD_RADAR_STATUS 0x0A04U
/** 协议命令 0x0A05，载荷容量 47 字节。 */
#define REFEREE_CMD_RADAR_BUFF 0x0A05U
/** 协议命令 0x0A06，载荷容量 6 字节。 */
#define REFEREE_CMD_RADAR_KEY 0x0A06U

/** 0x0301 机器人间通信的 data_cmd_id 下限（含）。 */
#define REFEREE_INTERACTION_ROBOT_MIN 0x0200U
/** 0x0301 机器人间通信的 data_cmd_id 上限（含）。 */
#define REFEREE_INTERACTION_ROBOT_MAX 0x02FFU

#endif
