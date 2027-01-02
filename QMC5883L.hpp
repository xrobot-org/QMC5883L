#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: QST QMC5883L 三轴磁力计驱动模块 / Driver Module for the QST QMC5883L 3-axis magnetometer
depends: []
=== END MANIFEST === */
// clang-format on

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>

#include "gpio.hpp"
#include "i2c.hpp"
#include "logger.hpp"
#include "message.hpp"
#include "ramfs.hpp"
#include "semaphore.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

// ----- QMC5883L Registers (datasheet Table 13) -----
#define QMC5883L_REG_X_LSB 0x00
#define QMC5883L_REG_X_MSB 0x01
#define QMC5883L_REG_Y_LSB 0x02
#define QMC5883L_REG_Y_MSB 0x03
#define QMC5883L_REG_Z_LSB 0x04
#define QMC5883L_REG_Z_MSB 0x05
#define QMC5883L_REG_STATUS 0x06  // bits: [2]DOR [1]OVL [0]DRDY
#define QMC5883L_REG_TEMP_LSB 0x07
#define QMC5883L_REG_TEMP_MSB 0x08
#define QMC5883L_REG_CTRL1 0x09      // OSR[7:6] RNG[5:4] ODR[3:2] MODE[1:0]
#define QMC5883L_REG_CTRL2 0x0A      // [7]SOFT_RST [6]ROL_PNT [0]INT_ENB(0=enable)
#define QMC5883L_REG_SET_RESET 0x0B  // recommend 0x01
#define QMC5883L_REG_CHIP_ID 0x0D    // returns 0xFF

// ----- I2C address (7-bit) -----
#define QMC5883L_I2C_ADDR (0x0D)  // raw 7-bit address

// ----- Driver configuration (match datasheet §7.1 Example) -----
#define QMC5883L_CTRL1_CONT_8G_200HZ_OSR512 \
  0x1D  // OSR=512,RNG=±8G,ODR=200Hz,MODE=Continuous
#define QMC5883L_CTRL2_ROLLOVER_ENABLE \
  0x40  // bit6=1, pointer roll-over; bit0=0 keeps INT enabled

// ±8G: 3000 LSB/G → 1000/3000 mG/LSB = 0.333333f
#define QMC5883L_SCALE_MG_PER_LSB (1000.0f / 3000.0f)

#define QMC5883L_MAG_RX_LEN 6

/**
 * @brief QMC5883L 三轴磁力计驱动，通过 I2C 读取并发布磁场数据，单位 mG。
 *        Driver for the QMC5883L 3-axis magnetometer; reads it over I2C and publishes
 *        the magnetic field in mG.
 */
class QMC5883L
{
 public:
  /**
   * @brief 构造 QMC5883L，初始化芯片并创建采集线程，初始化失败时每 100 ms 重试。
   *        Construct QMC5883L, initialize the chip and create the acquisition thread;
   *        a failed initialization is retried every 100 ms.
   *
   * @param interrupt 连接 DRDY 引脚的中断 GPIO。
   *                  Interrupt GPIO connected to the DRDY pin.
   * @param i2c 芯片所在的 I2C 总线。
   *            I2C bus of the chip.
   * @param ramfs 接收 `qmc5883l` 命令的 RamFS。
   *              RamFS that receives the `qmc5883l` command.
   * @param rotation 安装姿态四元数，分量顺序为 w、x、y、z。
   *                 Mounting rotation quaternion with components in the order w, x, y, z.
   * @param topic_name 磁场 Topic 名称。
   *                   Name of the magnetic-field Topic.
   * @param task_stack_depth 采集线程栈深。
   *                         Stack depth of the acquisition thread.
   */
  QMC5883L(LibXR::GPIO& interrupt, LibXR::I2C& i2c, LibXR::RamFS& ramfs,
           LibXR::Quaternion<float>&& rotation = {1.0f, 0.0f, 0.0f, 0.0f},
           const char* topic_name = "qmc5883l_mag", size_t task_stack_depth = 1536)
      : rotation_(std::move(rotation)),
        topic_mag_(LibXR::Topic::CreateTopic<decltype(mag_data_)>(topic_name)),
        int_drdy_(std::addressof(interrupt)),
        i2c_dev_(i2c.RegisterDevice(QMC5883L_I2C_ADDR)),
        i2c_mem_read_(
            LibXR::MakeSync(i2c_dev_.MemRead, std::chrono::milliseconds{I2C_TIMEOUT_MS})),
        i2c_mem_write_(LibXR::MakeSync(i2c_dev_.MemWrite,
                                       std::chrono::milliseconds{I2C_TIMEOUT_MS})),
        cmd_file_(LibXR::RamFS::CreateFile("qmc5883l", CommandFunc, this))
  {
    int_drdy_->DisableInterrupt();
    auto int_cb = LibXR::GPIO::Callback::Create(
        [](bool in_isr, QMC5883L* sensor) { sensor->new_data_.PostFromCallback(in_isr); },
        this);
    int_drdy_->RegisterCallback(int_cb);

    while (!Init())
    {
      XR_LOG_ERROR("QMC5883L: Init failed, retrying...\r\n");
      LibXR::Thread::Sleep(100);
    }

    XR_LOG_PASS("QMC5883L: Init succeeded.\r\n");
    ramfs.Add(cmd_file_);
    thread_.Create(this, ThreadFunc, "qmc5883l_thread", task_stack_depth,
                   LibXR::Thread::Priority::REALTIME);
  }

  /**
   * @brief 检查 CHIP_ID 并写入配置：连续模式、±8 G、200 Hz、OSR 512。
   *        Check CHIP_ID and write the configuration: continuous mode, ±8 G, 200 Hz,
   *        OSR 512.
   *
   * @return CHIP_ID 正确时为 true，否则为 false。
   *         true when CHIP_ID matches, false otherwise.
   */
  bool Init()
  {
    LibXR::Thread::Sleep(1);

    // CHIP ID should read 0xFF
    if (ReadReg(QMC5883L_REG_CHIP_ID) != 0xFF)
    {
      XR_LOG_ERROR("QMC5883L: wrong CHIP_ID.\r\n");
      return false;
    }

    if (!WriteReg(QMC5883L_REG_CTRL2, QMC5883L_CTRL2_ROLLOVER_ENABLE) ||
        !WriteReg(QMC5883L_REG_SET_RESET, 0x01) ||
        !WriteReg(QMC5883L_REG_CTRL1, QMC5883L_CTRL1_CONT_8G_200HZ_OSR512))
    {
      return false;
    }

    LibXR::Thread::Sleep(5);

    // DRDY 默认为低电平，数据就绪时拉高直到数据被读取，上升沿有效
    int_drdy_->EnableInterrupt();
    return true;
  }

  /**
   * @brief 采集线程：等待 DRDY 中断，读取并发布磁场数据。
   *        Acquisition thread: wait for the DRDY interrupt, then read and publish the
   *        magnetic field.
   *
   * @param sensor QMC5883L 实例。
   *               QMC5883L instance.
   */
  static void ThreadFunc(QMC5883L* sensor)
  {
    bool read_failed = false;
    while (true)
    {
      if (sensor->new_data_.Wait(100) == LibXR::ErrorCode::OK)
      {
        if (sensor->ReadMagnetometer())
        {
          read_failed = false;
          sensor->ParseMagData();
          sensor->topic_mag_.Publish(sensor->mag_data_);
        }
        else if (!read_failed)
        {
          read_failed = true;
          XR_LOG_WARN("QMC5883L: I2C read failed.\r\n");
        }
      }
      else
      {
        // 兜底轮询一次状态位，避免错过中断
        bool st_ok = false;
        const uint8_t st = sensor->ReadReg(QMC5883L_REG_STATUS, &st_ok);
        if (!st_ok)
        {
          if (!read_failed)
          {
            read_failed = true;
            XR_LOG_WARN("QMC5883L: I2C read failed.\r\n");
          }
        }
        else if (st & 0x01)
        {
          if (sensor->ReadMagnetometer())
          {
            read_failed = false;
            sensor->ParseMagData();
            sensor->topic_mag_.Publish(sensor->mag_data_);
          }
          else if (!read_failed)
          {
            read_failed = true;
            XR_LOG_WARN("QMC5883L: I2C read failed.\r\n");
          }
        }
        else
        {
          XR_LOG_WARN("QMC5883L: DRDY timeout.\r\n");
        }
      }
    }
  }

  /**
   * @brief 从 X_LSB 起读取 6 字节原始磁场数据到内部缓冲区。
   *        Read the 6 raw magnetic-field bytes starting at X_LSB into the internal
   *        buffer.
   */
  bool ReadMagnetometer()
  {
    return i2c_mem_read_(QMC5883L_REG_X_LSB,
                         LibXR::RawData(read_buffer_, sizeof(read_buffer_)),
                         LibXR::I2C::MemAddrLength::BYTE_8) == LibXR::ErrorCode::OK;
  }

  /**
   * @brief 把缓冲区中的原始数据换算为 mG 并按 rotation 旋转，
   *        原始值全为 0 时保持上一次的值。
   *        Convert the buffered raw data to mG and rotate it by rotation;
   *        the previous value is kept when all raw values are 0.
   */
  void ParseMagData()
  {
    std::array<int16_t, 3> raw;
    raw[0] = static_cast<int16_t>((read_buffer_[1] << 8) | read_buffer_[0]);
    raw[1] = static_cast<int16_t>((read_buffer_[3] << 8) | read_buffer_[2]);
    raw[2] = static_cast<int16_t>((read_buffer_[5] << 8) | read_buffer_[4]);

    if (raw[0] == 0 && raw[1] == 0 && raw[2] == 0)
    {
      return;
    }

    // 标度：mG
    Eigen::Matrix<float, 3, 1> vec;
    vec[0] = raw[0] * QMC5883L_SCALE_MG_PER_LSB;
    vec[1] = raw[1] * QMC5883L_SCALE_MG_PER_LSB;
    vec[2] = raw[2] * QMC5883L_SCALE_MG_PER_LSB;

    mag_data_ = rotation_ * vec;
  }

  /**
   * @brief 读取一个寄存器。
   *        Read one register.
   *
   * @param reg 寄存器地址。
   *            Register address.
   * @return 寄存器值。
   *         Register value.
   */
  uint8_t ReadReg(uint8_t reg, bool* ok = nullptr)
  {
    uint8_t data = 0;
    const auto ec = i2c_mem_read_(
        reg, LibXR::RawData(&data, sizeof(data)), LibXR::I2C::MemAddrLength::BYTE_8);
    if (ok != nullptr) *ok = (ec == LibXR::ErrorCode::OK);
    if (ec != LibXR::ErrorCode::OK)
    {
      LogI2cError("read", reg, ec);
      return 0U;
    }
    return data;
  }

  /**
   * @brief 写入一个寄存器。
   *        Write one register.
   *
   * @param reg 寄存器地址。
   *            Register address.
   * @param val 写入值。
   *            Value to write.
   */
  bool WriteReg(uint8_t reg, uint8_t val)
  {
    const auto ec = i2c_mem_write_(reg, LibXR::ConstRawData(&val, sizeof(val)),
                                   LibXR::I2C::MemAddrLength::BYTE_8);
    if (ec != LibXR::ErrorCode::OK)
    {
      LogI2cError("write", reg, ec);
      return false;
    }
    return true;
  }

  /**
   * @brief 监控回调：数据出现 NaN 或 Inf 时输出告警。
   *        Monitor callback: log a warning when the data contains NaN or Inf.
   */
  void OnMonitor(void)
  {
    if (std::isnan(mag_data_.x()) || std::isnan(mag_data_.y()) ||
        std::isnan(mag_data_.z()) || std::isinf(mag_data_.x()) ||
        std::isinf(mag_data_.y()) || std::isinf(mag_data_.z()))
    {
      XR_LOG_WARN("QMC5883L: NaN or Inf detected.\r\n");
    }
  }

  /**
   * @brief `qmc5883l` 命令入口，`show <time_ms> <interval_ms>` 周期打印磁场。
   *        Entry of the `qmc5883l` command; `show <time_ms> <interval_ms>` prints the
   *        magnetic field periodically.
   *
   * @param sensor QMC5883L 实例。
   *               QMC5883L instance.
   * @param argc 参数个数。
   *             Argument count.
   * @param argv 参数列表。
   *             Argument list.
   * @return 成功为 0，interval_ms 不大于 0 为 -1。
   *         0 on success, -1 when interval_ms is not greater than 0.
   */
  static int CommandFunc(QMC5883L* sensor, int argc, char** argv)
  {
    if (argc == 1)
    {
      LibXR::STDIO::Printf<"Usage:\r\n">();
      LibXR::STDIO::Printf<
          "  show [time_ms] [interval_ms] - Print sensor data "
          "periodically.\r\n">();
    }
    else if (argc == 4 && strcmp(argv[1], "show") == 0)
    {
      int time_ms = atoi(argv[2]);
      int interval_ms = atoi(argv[3]);
      if (interval_ms <= 0)
      {
        LibXR::STDIO::Printf<"Error: interval_ms must be greater than 0.\r\n">();
        return -1;
      }
      for (int i = 0; i < time_ms / interval_ms; i++)
      {
        LibXR::Thread::Sleep(interval_ms);
        LibXR::STDIO::Printf<"Mag(mG): x=%f, y=%f, z=%f\r\n">(
            sensor->mag_data_.x(), sensor->mag_data_.y(), sensor->mag_data_.z());
      }
    }
    return 0;
  }

 private:
  static constexpr uint32_t I2C_TIMEOUT_MS = 20U;
  static constexpr uint32_t I2C_WARN_INTERVAL_MS = 1000U;
  uint32_t last_i2c_warn_ms_ = 0U;

  void LogI2cError(const char* op, uint8_t reg, LibXR::ErrorCode ec)
  {
    const uint32_t now_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    if (last_i2c_warn_ms_ == 0U ||
        ((now_ms | 1U) - last_i2c_warn_ms_) >= I2C_WARN_INTERVAL_MS)
    {
      last_i2c_warn_ms_ = now_ms | 1U;
      XR_LOG_WARN("QMC5883L: I2C %s reg 0x%02X failed (ec=%d).\r\n", op, reg,
                  static_cast<int>(ec));
    }
  }

  LibXR::Quaternion<float> rotation_;
  Eigen::Matrix<float, 3, 1> mag_data_{0, 0, 0};
  LibXR::Topic topic_mag_;

  LibXR::GPIO* int_drdy_;
  LibXR::I2CDevice i2c_dev_;
  LibXR::SyncTimed<&LibXR::I2CDevice::MemRead> i2c_mem_read_;
  LibXR::SyncTimed<&LibXR::I2CDevice::MemWrite> i2c_mem_write_;

  LibXR::Semaphore new_data_;

  uint8_t read_buffer_[QMC5883L_MAG_RX_LEN] = {};

  LibXR::RamFS::File cmd_file_;
  LibXR::Thread thread_;
};
