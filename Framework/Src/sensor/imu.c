/*
 * 校准与调试：调用阈值、样本数及 KEY/API 请求见 imu.h。Debug ELF 可在首次初始化前设置请求：
 *   tbreak imu_init
 *   continue
 *   set variable forceCalibration = 1
 *   continue
 * 已运行须先重启，不从调试器调用组件函数或运行期改零偏；请求标志不写 Flash，仅成功采集的新零偏保存。
 * RTT request=key/API/debug/auto 为请求来源，verify saved bias/collect new bias 为验证/完整采集；
 * source=Flash/new 为使用来源，不证明保存成功，calibration save failed 单独报告写入失败。
 * 内部观察：measuredTemperature_degC（°C）、heaterDuty（0..1）、gyroBias_rad_s（传感器坐标 rad/s）；
 * 公共状态/统计见 imu.h，flash_stats[0].errors 为硬件错误数，log.c 的 panicInfo 为组件故障记录。
 * 均非一致快照，优先 RTT 或不停核读取；停核前关闭加热，不依赖 TIM10 冻结，恢复后重启完整初始化。
 *
 * bmi088 独占 DRDY，ISR 记录序号/DWT 时间并释放静态二值信号量，任务同步等待 SPI DMA。
 * 读取期间同源新事件使结果丢弃；DRDY 可合并，已读批次进入有界 SPSC，ISR 时间非采样时间。
 * 新陀螺按实际间隔积分，加计独立缓存；相差超过 5 ms 时仅积分陀螺，有限等待，温度独立调度。
 * 先减传感器坐标零偏，再按安装四元数转机体系（默认单位旋转）；加计低通 tau=10 ms，仅新加计更新，公开比力未滤波。
 * 保存零偏验证中任一轴残差超过 0.01 rad/s 则完整重校准。
 * 校准负载：版本、配置、零偏、温度，key=1、版本=3、24 B；非法/缺失/版本或长度不符重校准，不回溯语义无效旧值。
 * flash 负责 CRC16、最新值索引和双扇区提交；仅初始化写，停加热后擦写，再稳定、静止复核和建倾角。
 * 写失败记录日志并使用 RAM 结果，下次启动重查。达到预热阈值后只用 PID，不退回固定功率，首次 dt=1.3 s，其后实际间隔。
 * 温度每 1.3 s 读取并更新 PID/稳定判定；传感器约 1.28 s 更新，重复值不能证明新样本或排除冻结。
 */
#include "sensor/imu.h"

#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "algorithm/attitude.h"
#include "algorithm/pid.h"
#include "algorithm/smoother.h"
#include "bsp/flash.h"
#include "bsp/gpio.h"
#include "bsp/pwm.h"
#include "core/dwt.h"
#include "debug/log.h"
#include "device/bmi088.h"

#define IMU_CALIBRATION_GYRO_LIMIT 0.15f
#define IMU_CALIBRATION_GYRO_SPAN 0.05f
#define IMU_CALIBRATION_BIAS_TOLERANCE 0.01f
#define IMU_CALIBRATION_ACCEL_MIN 8.0f
#define IMU_CALIBRATION_ACCEL_MAX 11.6f
#define IMU_MAX_INTERVAL_US 100000ULL
#define IMU_ACCEL_MAX_AGE_US 5000ULL
#define IMU_ATTITUDE_KP 2.0f
#define IMU_ATTITUDE_KI 0.0f
#define IMU_TASK_STACK_WORDS 512U
#define IMU_SAMPLE_CAPACITY 16U
#define IMU_TEMPERATURE_PERIOD_MS 1300U
#define IMU_TEMPERATURE_MAX_GAP_MS 3000U
#define IMU_TEMPERATURE_PREHEAT 45.0f
#define IMU_TEMPERATURE_TARGET 47.5f
#define IMU_TEMPERATURE_STABLE_MIN 47.0f
#define IMU_TEMPERATURE_STABLE_MAX 48.0f
#define IMU_TEMPERATURE_CUTOFF 50.0f
#define IMU_TEMPERATURE_PREHEAT_DUTY 1.0f
#define IMU_TEMPERATURE_REGULATION_MAX_DUTY 0.5f
#define IMU_TEMPERATURE_STABLE_MS 10000U
#define IMU_TEMPERATURE_TIMEOUT_MS 300000U

#define CALIBRATION_VERSION 3U
#define CALIBRATION_KEY 1U
/* BMI088 +/-3g, 800Hz; +/-2000deg/s, 1000Hz/116Hz. */
#define CALIBRATION_CONFIG 0x0380F074U
typedef enum { HEATING_OFF, HEATING_PREHEATING, HEATING_REGULATING, HEATING_READY } heating_phase_t;

/** IMU 双缓冲发布槽中的快照。 */
typedef struct {
  imu_t data;         /**< 机体测量与姿态快照。 */
  uint64_t sample_us; /**< 陀螺样本事件时间，微秒。 */
  uint64_t accel_us;  /**< 本槽加计样本事件时间，微秒。 */
  bool valid;         /**< 本槽是否保存有效快照。 */
} imu_record_t;

/** 保存到 Flash 的 IMU 校准负载。 */
typedef struct {
  uint32_t version;       /**< 记录格式版本。 */
  uint32_t config;        /**< 传感器量程及采样配置标识。 */
  float bias_rad_s[3];    /**< 传感器坐标系三轴陀螺零偏，rad/s。 */
  float temperature_degC; /**< 校准时的温度，°C。 */
} calibration_record_t;

/** 独立发布的温度观测，不依赖姿态更新成功。 */
typedef struct {
  float value_degC;      /**< 温度，°C。 */
  uint32_t sampledAt_ms; /**< 读取开始时刻，毫秒。 */
  bool valid;            /**< 本次温度读取成功。 */
} temperature_record_t;

/** @cond IMU_INTERNAL */
/* 原始采集结果只在线程间传递，不包含解算状态。返回码与 fetch 接口一致。 */
typedef struct {
  float accel_m_s2[3];
  float gyro_rad_s[3];
  uint64_t accel_us;
  uint64_t gyro_us;
  int accelResult;
  int gyroResult;
} sample_t;
/** @endcond */

static pid_t temperaturePid;
static heating_phase_t heatingPhase;
static bool heatingStarted, stable, everReady;
static uint32_t heatingStart_ms, lastObservation_ms, stableSince_ms;
/* 仅供调试器观测，不作为跨任务查询接口。 */
static volatile float measuredTemperature_degC, heaterDuty;

volatile imu_temperature_status_t imu_temperature_status;

static attitude_t filter;
static float gyroBias_rad_s[3];
static uint64_t lastSample_us;
static bool initialized;
static volatile imu_record_t records[2];
static volatile uint32_t publishedSlot;

/* Fixed sensor-to-body installation; identity until the application mounting is defined. */
static const quaternion_t installation = {.w = 1.0f};
static smoother_t accelFilters[3];
static float bodyAccel_m_s2[3], filteredAccel_m_s2[3];
static bmi088_event_t consumedAccel, consumedGyro;
static uint64_t accelTime_us;
static bool forceCalibration, temperatureReadStarted, yawAnchored;
static uint32_t temperatureReadAt_ms;
static float previousYaw_rad;
static double totalYaw_rad;

volatile imu_stats_t imu_stats;

static volatile temperature_record_t temperatureRecords[2];
static volatile uint32_t temperatureSlot;

/* 单核 SPSC：采集只写 head，解算只写 tail；槽复制完成后发布索引。
 * 槽及索引均 volatile，消费者释放前生产者不得复用，不依赖任务调度锁。 */
static volatile sample_t samples[IMU_SAMPLE_CAPACITY];
static volatile uint32_t sampleHead, sampleTail;
static TaskHandle_t estimateWorker;

void bmi088_init(void);

static int stopHeating(imu_temperature_status_t status) {
  heatingPhase = HEATING_OFF;
  heatingStarted = stable = false;
  pwm_setDuty(PWM_HEATER, 0.0f);
  heaterDuty = 0.0f;
  imu_temperature_status = pwm_stop(PWM_HEATER) == 0 ? status : IMU_TEMPERATURE_PWM_ERROR;
  return -1;
}

static void configureTemperature(void) {
  (void)stopHeating(IMU_TEMPERATURE_OFF);
  if (imu_temperature_status == IMU_TEMPERATURE_PWM_ERROR)
    debug_panic("IMU heater initial stop failed");
  const pid_config_t config = {
      .kp = 0.05f,
      .ki = 0.005f,
      .outputMin = 0.0f,
      .outputMax = IMU_TEMPERATURE_REGULATION_MAX_DUTY,
      .integralLimit =
          {
              .enabled = true,
              .min = 0.0f,
              .max = IMU_TEMPERATURE_REGULATION_MAX_DUTY,
          },
      .derivativeOnMeasurement = {.enabled = true},
  };
  pid_create(&temperaturePid, &config);
  stable = everReady = false;
  heatingStart_ms = lastObservation_ms = xTaskGetTickCount();
  heatingPhase = HEATING_PREHEATING;
  imu_temperature_status = IMU_TEMPERATURE_PREHEATING;
}

static int updateTemperature(float temperature_degC) {
  if (heatingPhase == HEATING_OFF)
    return -1;
  uint32_t now_ms = xTaskGetTickCount();
  if (temperature_degC >= IMU_TEMPERATURE_CUTOFF)
    return stopHeating(IMU_TEMPERATURE_OVER_LIMIT);
  if (now_ms - lastObservation_ms > IMU_TEMPERATURE_MAX_GAP_MS)
    return stopHeating(IMU_TEMPERATURE_TIMING_ERROR);
  uint32_t elapsed_ms = now_ms - lastObservation_ms;
  lastObservation_ms = now_ms;
  if (!everReady && now_ms - heatingStart_ms >= IMU_TEMPERATURE_TIMEOUT_MS)
    return stopHeating(IMU_TEMPERATURE_TIMEOUT);
  bool inStableRange = temperature_degC >= IMU_TEMPERATURE_STABLE_MIN && temperature_degC <= IMU_TEMPERATURE_STABLE_MAX;
  if (!inStableRange) {
    stable = false;
    if (heatingPhase == HEATING_READY) {
      heatingPhase = HEATING_REGULATING;
    }
  }
  float duty = IMU_TEMPERATURE_PREHEAT_DUTY;
  bool enteringRegulation = heatingPhase == HEATING_PREHEATING && temperature_degC >= IMU_TEMPERATURE_PREHEAT;
  if (enteringRegulation) {
    float proportional = temperaturePid.config.kp * (IMU_TEMPERATURE_TARGET - temperature_degC);
    float trackingDuty = fminf(heaterDuty, temperaturePid.config.outputMax);
    pid_reset(&temperaturePid, trackingDuty - proportional);
    heatingPhase = HEATING_REGULATING;
  }
  if (heatingPhase == HEATING_REGULATING || heatingPhase == HEATING_READY) {
    float dt_s = enteringRegulation ? (float)IMU_TEMPERATURE_PERIOD_MS * 0.001f : (float)elapsed_ms * 0.001f;
    duty = pid_step(&temperaturePid, IMU_TEMPERATURE_TARGET, temperature_degC, dt_s);
  }
  pwm_setDuty(PWM_HEATER, duty);
  heaterDuty = duty;
  if (!heatingStarted && duty > 0.0f) {
    if (pwm_start(PWM_HEATER) != 0)
      return stopHeating(IMU_TEMPERATURE_PWM_ERROR);
    heatingStarted = true;
  }
  if (inStableRange) {
    if (!stable) {
      stable = true;
      stableSince_ms = now_ms;
    }
    if (now_ms - stableSince_ms >= IMU_TEMPERATURE_STABLE_MS) {
      heatingPhase = HEATING_READY;
      everReady = true;
    }
  }
  imu_temperature_status = heatingPhase == HEATING_READY        ? IMU_TEMPERATURE_READY
                           : heatingPhase == HEATING_REGULATING ? IMU_TEMPERATURE_REGULATING
                                                                : IMU_TEMPERATURE_PREHEATING;
  return 0;
}

static bool loadCalibration(calibration_record_t *out) {
  calibration_record_t record;
  if (flash_read(CALIBRATION_KEY, &record, sizeof(record)) != 0)
    return false;
  if (record.version != CALIBRATION_VERSION)
    return false;
  if (record.config != CALIBRATION_CONFIG)
    return false;
  if (record.temperature_degC < IMU_TEMPERATURE_STABLE_MIN)
    return false;
  if (record.temperature_degC > IMU_TEMPERATURE_STABLE_MAX)
    return false;
  for (unsigned i = 0; i < 3; ++i) {
    if (fabsf(record.bias_rad_s[i]) > IMU_CALIBRATION_GYRO_LIMIT)
      return false;
  }
  *out = record;
  return true;
}

void imu_recalibrate(void) {
  if (initialized)
    debug_panic("IMU recalibration requires restart");
  forceCalibration = true;
}

static void publishTemperature(float value_degC, uint32_t now_ms, bool valid) {
  uint32_t target = temperatureSlot ^ 1U;
  temperatureRecords[target] = (temperature_record_t){value_degC, now_ms, valid};
  temperatureSlot = target;
}

static int serviceTemperature(void) {
  uint32_t now_ms = xTaskGetTickCount();
  if (heatingPhase != HEATING_OFF && now_ms - lastObservation_ms > IMU_TEMPERATURE_MAX_GAP_MS)
    return stopHeating(IMU_TEMPERATURE_TIMING_ERROR);
  if (temperatureReadStarted && now_ms - temperatureReadAt_ms < IMU_TEMPERATURE_PERIOD_MS)
    return temperatureRecords[temperatureSlot].valid ? 0 : -1;
  temperatureReadStarted = true;
  temperatureReadAt_ms = now_ms;
  float temperature_degC;
  if (bmi088_readTemperature(&temperature_degC) != 0) {
    publishTemperature(0.0f, now_ms, false);
    if (heatingPhase != HEATING_OFF) {
      (void)stopHeating(IMU_TEMPERATURE_SENSOR_ERROR);
    }
    return -1;
  }
  measuredTemperature_degC = temperature_degC;
  publishTemperature(temperature_degC, now_ms, true);
  return heatingPhase != HEATING_OFF ? updateTemperature(temperature_degC) : 0;
}

/* The before/after sequence check rejects reads overlapping the next same-source DRDY. */
static int acquireAccel(float raw_m_s2[3], uint64_t *sample_us) {
  bmi088_event_t before, gyro, after;
  bmi088_getEvents(&before, &gyro);
  if (before.sequence == consumedAccel.sequence)
    return 1;
  uint32_t delta = before.sequence - consumedAccel.sequence;
  imu_stats.accelMerged += delta - 1U;
  consumedAccel = before;
  if (bmi088_readAccel(raw_m_s2) != 0)
    return -1;
  /* 读取期间出现新事件时丢弃结果，避免混合样本。 */
  bmi088_getEvents(&after, &gyro);
  if (after.sequence != before.sequence) {
    ++imu_stats.accelRejected;
    return 1;
  }
  *sample_us = before.timeUs;
  imu_stats.accelSequence = before.sequence;
  return 0;
}

static int updateAccel(const float raw_m_s2[3], uint64_t sample_us) {
  float body_m_s2[3], filtered_m_s2[3];
  vector_t rotated = quaternion_rotateVector(&installation, raw_m_s2);
  body_m_s2[0] = rotated.x;
  body_m_s2[1] = rotated.y;
  body_m_s2[2] = rotated.z;
  float dt_s = accelTime_us ? (float)(sample_us - accelTime_us) * 1e-6f : 0.00125f;
  if (dt_s <= 0.0f)
    return -1;
  smoother_t next[3];
  memcpy(next, accelFilters, sizeof(next));
  for (unsigned i = 0; i < 3; ++i) {
    filtered_m_s2[i] = smoother_step(&next[i], body_m_s2[i], dt_s);
  }
  memcpy(accelFilters, next, sizeof(next));
  memcpy(bodyAccel_m_s2, body_m_s2, sizeof(body_m_s2));
  memcpy(filteredAccel_m_s2, filtered_m_s2, sizeof(filtered_m_s2));
  accelTime_us = sample_us;
  return 0;
}

/* 校准在线程启动前串行采集并更新加计缓存。 */
static int fetchAccel(void) {
  float raw_m_s2[3];
  uint64_t sample_us;
  int result = acquireAccel(raw_m_s2, &sample_us);
  return result == 0 ? updateAccel(raw_m_s2, sample_us) : result;
}
static int fetchGyro(float raw_rad_s[3], uint64_t *sample_us) {
  bmi088_event_t accel, before, after;
  bmi088_getEvents(&accel, &before);
  if (before.sequence == consumedGyro.sequence)
    return 1;
  uint32_t delta = before.sequence - consumedGyro.sequence;
  imu_stats.gyroMerged += delta - 1U;
  consumedGyro = before;
  if (bmi088_readGyro(raw_rad_s) != 0)
    return -1;
  bmi088_getEvents(&accel, &after);
  if (after.sequence != before.sequence) {
    ++imu_stats.gyroRejected;
    return 1;
  }
  *sample_us = before.timeUs;
  imu_stats.gyroSequence = before.sequence;
  uint64_t latency_us = dwt_getUs() - before.timeUs;
  if (latency_us > imu_stats.maxLatencyUs) {
    imu_stats.maxLatencyUs = latency_us > UINT32_MAX ? UINT32_MAX : (uint32_t)latency_us;
  }
  return 0;
}
static void warmup(void) {
  while (imu_temperature_status != IMU_TEMPERATURE_READY) {
    if (serviceTemperature() != 0)
      debug_panic("IMU warmup failed");
    vTaskDelay(10U);
  }
}
/* Return means calibration data are complete; gyro averages remain in sensor coordinates. */
static const char *collectCalibration(uint32_t duration_ms, uint32_t minimumSamples, float mean_rad_s[3],
                                      quaternion_t *initial) {
  float sum_rad_s[3] = {0}, low_rad_s[3] = {0}, high_rad_s[3] = {0}, accelSum_m_s2[3] = {0};
  uint32_t count = 0, accelCount = 0, start_ms = xTaskGetTickCount();
  bmi088_getEvents(&consumedAccel, &consumedGyro);
  while (xTaskGetTickCount() - start_ms < duration_ms) {
    (void)bmi088_wait(10U);
    if (serviceTemperature() != 0 || imu_temperature_status != IMU_TEMPERATURE_READY)
      return "IMU calibration temperature invalid";
    int accResult = fetchAccel();
    if (accResult < 0)
      return "IMU calibration accel read failed";
    if (accResult == 0) {
      float norm_m_s2 = hypotf(hypotf(bodyAccel_m_s2[0], bodyAccel_m_s2[1]), bodyAccel_m_s2[2]);
      if (norm_m_s2 < IMU_CALIBRATION_ACCEL_MIN || norm_m_s2 > IMU_CALIBRATION_ACCEL_MAX)
        return "IMU accel norm out of range";
      for (unsigned i = 0; i < 3; ++i) {
        accelSum_m_s2[i] += bodyAccel_m_s2[i];
      }
      ++accelCount;
    }
    float raw_rad_s[3];
    uint64_t sample_us;
    int result = fetchGyro(raw_rad_s, &sample_us);
    if (result < 0)
      return "IMU calibration gyro read failed";
    if (result > 0)
      continue;
    for (unsigned i = 0; i < 3; ++i) {
      if (fabsf(raw_rad_s[i]) > IMU_CALIBRATION_GYRO_LIMIT)
        return "IMU gyro out of range";
      if (!count || raw_rad_s[i] < low_rad_s[i]) {
        low_rad_s[i] = raw_rad_s[i];
      }
      if (!count || raw_rad_s[i] > high_rad_s[i]) {
        high_rad_s[i] = raw_rad_s[i];
      }
      if (high_rad_s[i] - low_rad_s[i] > IMU_CALIBRATION_GYRO_SPAN)
        return "IMU gyro unstable";
      sum_rad_s[i] += raw_rad_s[i];
    }
    ++count;
  }
  if (count < minimumSamples || accelCount < duration_ms / 2U)
    return "IMU calibration insufficient samples";
  for (unsigned i = 0; i < 3; ++i) {
    mean_rad_s[i] = sum_rad_s[i] / (float)count;
  }
  float roll_rad = atan2f(accelSum_m_s2[1], accelSum_m_s2[2]);
  float pitch_rad = atan2f(-accelSum_m_s2[0], hypotf(accelSum_m_s2[1], accelSum_m_s2[2]));
  *initial = quaternion_fromEuler(roll_rad, pitch_rad, 0.0f);
  return NULL;
}

static int update(const sample_t *sample, imu_t *out) {
  if (sample->accelResult < 0 || sample->gyroResult < 0)
    return -1;
  if (sample->accelResult == 0 && updateAccel(sample->accel_m_s2, sample->accel_us) < 0)
    return -1;
  if (sample->gyroResult > 0)
    return 1;
  uint64_t sample_us = sample->gyro_us;
  uint64_t elapsed_us = sample_us - lastSample_us;
  lastSample_us = sample_us;
  if (elapsed_us == 0 || elapsed_us > IMU_MAX_INTERVAL_US || dwt_getUs() - sample_us > IMU_MAX_INTERVAL_US) {
    yawAnchored = false;
    return -1;
  }
  imu_t data = {0};
  float corrected_rad_s[3];
  for (unsigned i = 0; i < 3; ++i) {
    corrected_rad_s[i] = sample->gyro_rad_s[i] - gyroBias_rad_s[i];
  }
  vector_t rotated = quaternion_rotateVector(&installation, corrected_rad_s);
  data.gyro[0] = rotated.x;
  data.gyro[1] = rotated.y;
  data.gyro[2] = rotated.z;
  memcpy(data.accel, bodyAccel_m_s2, sizeof(bodyAccel_m_s2));
  float zero_m_s2[3] = {0};
  /* Cache may be newer than this gyro if both events arrived while waking. */
  bool freshAccel = accelTime_us && (accelTime_us > sample_us ? accelTime_us - sample_us : sample_us - accelTime_us) <=
                                        IMU_ACCEL_MAX_AGE_US;
  /* 先计算下一姿态，完成后再发布滤波器状态。 */
  attitude_t next = filter;
  data.orientation =
      attitude_step(&next, data.gyro, freshAccel ? filteredAccel_m_s2 : zero_m_s2, (float)elapsed_us * 1e-6f);
  euler_t angles = quaternion_toEuler(&next.orientation);
  double w = next.orientation.w, x = next.orientation.x, y = next.orientation.y, z = next.orientation.z;
  double ww = w * w, xx = x * x, yy = y * y, zz = z * z;
  double horizontal = hypot(ww + xx - yy - zz, 2.0 * (x * y + w * z));
  if (horizontal <= 1e-6 * (ww + xx + yy + zz)) {
    yawAnchored = false;
  } else {
    if (yawAnchored) {
      totalYaw_rad += remainder((double)angles.yaw - previousYaw_rad, 6.2831853071795864769);
    }
    previousYaw_rad = angles.yaw;
    yawAnchored = true;
  }
  filter = next;
  data.roll = angles.roll;
  data.pitch = angles.pitch;
  data.yaw = angles.yaw;
  data.totalYaw = totalYaw_rad;
  *out = data;
  ++imu_stats.updates;
  return 0;
}
static void acquireTask(void *argument) {
  (void)argument;
  for (;;) {
    (void)bmi088_wait(10U);
    (void)serviceTemperature();
    sample_t sample = {0};
    sample.accelResult = acquireAccel(sample.accel_m_s2, &sample.accel_us);
    sample.gyroResult = fetchGyro(sample.gyro_rad_s, &sample.gyro_us);
    if ((sample.accelResult < 0 || sample.gyroResult < 0) && heatingPhase != HEATING_OFF) {
      (void)stopHeating(IMU_TEMPERATURE_SENSOR_ERROR);
    }
    if (sample.accelResult > 0 && sample.gyroResult > 0)
      continue;
    uint32_t head = sampleHead;
    if ((uint32_t)(head - sampleTail) == IMU_SAMPLE_CAPACITY) {
      ++imu_stats.sampleDropped;
      continue;
    }
    samples[head % IMU_SAMPLE_CAPACITY] = sample;
    sampleHead = head + 1U;
    xTaskNotifyGive(estimateWorker);
  }
}

static void estimateTask(void *argument) {
  (void)argument;
  for (;;) {
    uint32_t tail = sampleTail;
    if (tail == sampleHead) {
      (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      continue;
    }
    sample_t sample = samples[tail % IMU_SAMPLE_CAPACITY];
    sampleTail = tail + 1U;
    imu_t data;
    int result = update(&sample, &data);
    if (result > 0)
      continue;
    uint32_t target = publishedSlot ^ 1U;
    if (result == 0) {
      records[target].data = data;
      records[target].sample_us = lastSample_us;
      records[target].accel_us = accelTime_us;
    }
    records[target].valid = result == 0;
    publishedSlot = target;
  }
}
static bool biasMatches(const float measured_rad_s[3], const float expected_rad_s[3]) {
  for (unsigned i = 0; i < 3; ++i) {
    if (fabsf(measured_rad_s[i] - expected_rad_s[i]) > IMU_CALIBRATION_BIAS_TOLERANCE)
      return false;
  }
  return true;
}

void imu_init(void) {
  if (initialized)
    debug_panic("IMU already initialized");
  bool keyPressed = !gpio_read(GPIO_KEY);
  forceCalibration = forceCalibration || keyPressed;
  const char *requestSource;
  if (keyPressed) {
    requestSource = "key";
  } else if (forceCalibration) {
    requestSource = "API/debug";
  } else {
    requestSource = "auto";
  }
  (void)debug_log("IMU calibration request=%s\n", requestSource);
  configureTemperature();
  bmi088_init();
  for (unsigned i = 0; i < 3; ++i) {
    smoother_create(&accelFilters[i], 0.01f);
  }
  warmup();
  calibration_record_t saved = {0};
  bool useSaved = loadCalibration(&saved) && !forceCalibration;
  quaternion_t initial;
  float mean_rad_s[3];
  const char *error = NULL;
  if (useSaved) {
    (void)debug_log("IMU calibration: verify saved bias\n");
    error = collectCalibration(400U, 320U, mean_rad_s, &initial);
    if (error)
      goto failed;
    useSaved = biasMatches(mean_rad_s, saved.bias_rad_s);
  }
  if (useSaved) {
    memcpy(gyroBias_rad_s, saved.bias_rad_s, sizeof(gyroBias_rad_s));
  } else {
    (void)debug_log("IMU calibration: collect new bias\n");
    error = collectCalibration(3000U, 2400U, mean_rad_s, &initial);
    if (error)
      goto failed;
    memcpy(gyroBias_rad_s, mean_rad_s, sizeof(gyroBias_rad_s));
    calibration_record_t record = {
        .version = CALIBRATION_VERSION, .config = CALIBRATION_CONFIG, .temperature_degC = measuredTemperature_degC};
    memcpy(record.bias_rad_s, mean_rad_s, sizeof(mean_rad_s));
    (void)stopHeating(IMU_TEMPERATURE_OFF);
    if (imu_temperature_status == IMU_TEMPERATURE_PWM_ERROR)
      debug_panic("IMU heater stop before Flash failed");
    if (flash_write(CALIBRATION_KEY, &record, sizeof(record)) != 0) {
      (void)debug_log("IMU calibration save failed\n");
    }
    configureTemperature();
    temperatureReadStarted = false;
    warmup();
    /* Flash 停顿后重新建立倾角，并复核已选零偏。 */
    float checkedMean_rad_s[3];
    error = collectCalibration(400U, 320U, checkedMean_rad_s, &initial);
    if (error)
      goto failed;
    if (!biasMatches(checkedMean_rad_s, gyroBias_rad_s)) {
      error = "IMU bias changed after save";
      goto failed;
    }
  }
  attitude_create(&filter, &initial, IMU_ATTITUDE_KP, IMU_ATTITUDE_KI);
  imu_stats.loadedCalibration = useSaved;
  (void)debug_log("IMU calibration source=%s\n", useSaved ? "Flash" : "new");
  lastSample_us = consumedGyro.timeUs;
  yawAnchored = true;
  previousYaw_rad = 0.0f;
  totalYaw_rad = 0.0;
  records[0].valid = records[1].valid = false;
  initialized = true;
  vTaskSuspendAll();
  if (xTaskCreate(estimateTask, "imuEstimate", IMU_TASK_STACK_WORDS, NULL, 16, &estimateWorker) != pdPASS ||
      xTaskCreate(acquireTask, "imuAcquire", IMU_TASK_STACK_WORDS, NULL, 40, NULL) != pdPASS) {
    (void)stopHeating(IMU_TEMPERATURE_OFF);
    debug_panic("IMU task create failed");
  }
  (void)xTaskResumeAll();
  return;

failed:
  (void)stopHeating(IMU_TEMPERATURE_OFF);
  debug_panic("%s", error);
}
int imu_read(imu_t *out) {
  if (!out || !initialized)
    debug_panic("IMU invalid read");
  imu_record_t record = records[publishedSlot];
  uint64_t now_us = dwt_getUs();
  if (!record.valid)
    return -1;
  if (now_us - record.sample_us > IMU_MAX_INTERVAL_US)
    return -1;
  if (!record.accel_us)
    return -1;
  if (now_us - record.accel_us > IMU_ACCEL_MAX_AGE_US)
    return -1;
  *out = record.data;
  return 0;
}

int imu_readTemperature(float *out) {
  if (!out || !initialized)
    debug_panic("IMU invalid temperature read");
  /* 温度由 High 采集线程发布，不能沿用姿态的高优先级读者假设。 */
  taskENTER_CRITICAL();
  temperature_record_t record = temperatureRecords[temperatureSlot];
  taskEXIT_CRITICAL();
  if (!record.valid || (uint32_t)(xTaskGetTickCount() - record.sampledAt_ms) > IMU_TEMPERATURE_MAX_GAP_MS)
    return -1;
  *out = record.value_degC;
  return 0;
}
