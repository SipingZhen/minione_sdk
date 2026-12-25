#include "canport.h"
#include "crc.h"
#include "convert.h"

#include <algorithm>
#include <cctype>
#include <string>


// #define  CANPORT_LOG_PATH "./log"
#ifdef CANPORT_LOG_PATH
#include <mutex>

static std::mutex canport_log_mutex[256];
static FILE *canport_log_file[256] = {};
#endif


CanPort::CanPort(uint8_t port_id, const std::map<uint8_t, std::string>& motors, const std::string& device)
{
    init(port_id, motors, device);
}

CanPort::CanPort(uint8_t _can_port_id, const std::map<uint8_t, std::string>& map_id_name)
{
    init(_can_port_id, map_id_name);
}


CanPort::CanPort(uint8_t _can_port_id, std::initializer_list<int> id_list)
{
    std::map<uint8_t, std::string> map_id_name;

    for (int id : id_list)
    {
        map_id_name.insert({static_cast<uint8_t>(id), ""});
    }

    init(_can_port_id, map_id_name);
}


CanPort::~CanPort()
{
    PRINT_INFO_G("[CanPort%d] close", can_port_id);
    // 等待读取完成后再关闭串口，避免接收线程使用已关闭的文件描述符。
    stop_recv.store(true);
    if (ser_recv_thread.joinable())
    {
        ser_recv_thread.join();
    }
    close_serial_safely();

#ifdef CANPORT_LOG_PATH
    std::lock_guard<std::mutex> lock(canport_log_mutex[can_port_id]);
    if (canport_log_file[can_port_id] != nullptr)
    {
        std::fclose(canport_log_file[can_port_id]);
        canport_log_file[can_port_id] = nullptr;
    }
#endif
}


void CanPort::init(uint8_t _can_port_id, const std::map<uint8_t, std::string>& map_id_name,
                   const std::string& device)
{
    sdk_version.data32 = HIGHTORQUE_ROBOT_VERSION;
    comm_version.data32 = 0;

    PRINT_INFO_G("SDK version: v%d.%d.%d", sdk_version.major, sdk_version.minor, sdk_version.patch);

    if (_can_port_id < 1)
    {
        PRINT_ERROR("can_port_id err: got %d, must be >= 1", _can_port_id);
        exit(1);
    }
    can_port_id = _can_port_id;

#ifdef CANPORT_LOG_PATH
    {
        std::string canport_log_file_path = CANPORT_LOG_PATH;
        if (!canport_log_file_path.empty() && canport_log_file_path.back() != '/')
        {
            canport_log_file_path += '/';
        }
        canport_log_file_path += "canport_" + std::to_string(can_port_id) + ".log";

        std::lock_guard<std::mutex> lock(canport_log_mutex[can_port_id]);
        canport_log_file[can_port_id] = std::fopen(canport_log_file_path.c_str(), "a");
        if (canport_log_file[can_port_id] == nullptr)
        {
            PRINT_ERROR("[CanPort%d] log file open err: %s", can_port_id, canport_log_file_path.c_str());
        }
    }
#endif

    const size_t id_num = map_id_name.size();
    if (id_num < 1 || id_num > 30)
    {
        PRINT_ERROR("map_id_name err: got %zu, valid range [1, 30]", id_num);
        exit(1);
    }

    // 建立状态缓存。反馈帧按 ID 更新缓存，控制帧也按 ID 定位槽位。
    for (const auto& it : map_id_name)
    {
        const uint8_t id = it.first;
        if (id < 1 || id > 30)
        {
            PRINT_ERROR("map_id_name err: id %d, valid range [1, 30]", id);
            exit(1);
        }
        if (id_max < id)
        {
            id_max = id;
        }
        motor_state_t state = {};
        state.position = 999.0f;
        state.name = it.second;
        map_motors_state.emplace(id, state);
    }

    PRINT_INFO_G("[CanPort%d] init", can_port_id);
    if (!device.empty())
    {
        ser_init(device);
    }
    else
    {
        // Keep the legacy index-based constructors for the bench examples.
        static const auto ser_list = get_ser_list();
        if (_can_port_id > ser_list.size())
        {
            PRINT_ERROR("[CanPort%d] not enough serial ports: found %zu, need %d", _can_port_id, ser_list.size(), _can_port_id);
            exit(1);
        }
        ser_init(ser_list[can_port_id - 1]);
    }
    // 查询版本和初始化应答由串口接收线程写回。
    update_comm_version();
    const auto version = get_comm_version();
    if (version.data32 < VER_COMBINE(6, 0, 0))
    {
        PRINT_ERROR("[CanPort%d] comm board version too low: v%d.%d.%d, require >= v6.0.0", can_port_id, version.major, version.minor, version.patch);
        exit(1);
    }

    comm_init();
    set_cache_num(map_motors_state.size());

    check_motor_version();
    check_motor_model();

    request_motor_state();
    request_motor_state();

    PRINT_INFO_G("[CanPort%d] init ok", can_port_id);
}


void CanPort::port_tdata_clean(const uint8_t mode, const uint16_t len)
{
    // 命令切换时重建帧头并清空本次命令的载荷区。
    if (prot_tdata.head.s.cmd != mode)
    {
        prot_tdata.head.s.head = PROT_HEAD;
        prot_tdata.head.s.cmd = mode;
        prot_tdata.head.s.len = len;
        memset(&prot_tdata.data, 0, len);
    }
}


std::vector<std::string> CanPort::get_ser_list()
{
    std::vector<serial::PortInfo> all_ports = serial::list_ports();
    std::vector<serial::PortInfo> com_board_ports;

    for (const auto& port_info : all_ports)
    {
        std::string hw = port_info.hardware_id;
        std::transform(hw.begin(), hw.end(), hw.begin(),
            [](unsigned char ch) { return static_cast<char>(std::toupper(ch)); });

        // Linux 和 Windows 的串口枚举结果使用不同格式呈现同一组 USB 标识。
        const bool linux_id = hw.find("VID:PID=CAF1:FFFF") != std::string::npos;
        const bool windows_id = hw.find("VID_CAF1") != std::string::npos &&
                                hw.find("PID_FFFF") != std::string::npos;

        if (linux_id || windows_id)
        {
            com_board_ports.push_back(port_info);
        }
    }

#ifdef _WIN32
    std::sort(com_board_ports.begin(), com_board_ports.end(),
        [](const serial::PortInfo& left, const serial::PortInfo& right)
        {
            return left.hardware_id < right.hardware_id;
        });
#endif

    PRINT_INFO("detected %zu serial port(s):", com_board_ports.size());
    for (uint8_t i = 0; i < com_board_ports.size(); i++)
    {
        PRINT_INFO("  [CanPort%d] serial -> %s", i + 1, com_board_ports[i].port.c_str());
    }

    std::vector<std::string> port_names;
    port_names.reserve(com_board_ports.size());
    for (const auto& port_info : com_board_ports)
    {
        port_names.push_back(port_info.port);
    }

    return port_names;
}


void CanPort::ser_init(std::string port_name)
{
    PRINT_INFO_G("[CanPort%d] serial port: %s", can_port_id, port_name.c_str());

    ser_dev.setPort(port_name.c_str());
    ser_dev.setBaudrate(4000000);
    serial::Timeout timeout = serial::Timeout::simpleTimeout(100);
    ser_dev.setTimeout(timeout);

    try
    {
        ser_dev.open();
    }
    catch(const std::exception& e)
    {
        PRINT_ERROR("[CanPort%d] serial open err: %s, %s", can_port_id, port_name.c_str(), e.what());
        exit(1);
    }
    
    PRINT_INFO_G("[CanPort%d] serial port %s init ok", can_port_id, port_name.c_str());
    ser_recv_thread = std::thread(&CanPort::recv, this);
}

void CanPort::close_serial_safely()
{
    const std::lock_guard<std::mutex> lock(ser_close_mutex);
    try
    {
        if (ser_dev.isOpen())
        {
            ser_dev.close();
        }
    }
    catch (const std::exception&)
    {
    }
}


void CanPort::update_comm_version()
{
    port_tdata_clean(MODE_COMM_VERSION, 0);

    for (int i = 0; i < 5; i++)
    {
        send();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        const std::lock_guard<std::mutex> lock(feedback_mutex);
        if (comm_version.data32 >= VER_COMBINE(3, 0, 0))
        {
            PRINT_INFO_G("[CanPort%d] comm board version: v%d.%d.%d", can_port_id, comm_version.major, comm_version.minor, comm_version.patch);
            return;
        }
    }

    PRINT_ERROR("[CanPort%d] failed to get comm board version", can_port_id);
    exit(1);
}


void CanPort::comm_init()
{
    port_tdata_clean(MODE_COMM_INIT, 0);

    prot_tdata.head.s.len = 0;

    {
        const std::lock_guard<std::mutex> lock(feedback_mutex);
        comm_init_flag = 0;
    }
    for (int i = 0; i < 5; i++)
    {
        send();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        const std::lock_guard<std::mutex> lock(feedback_mutex);
        if (comm_init_flag != 0)
        {
            PRINT_INFO_G("[CanPort%d] comm init ok", can_port_id);
            return;
        }
    }

    PRINT_ERROR("[CanPort%d] comm init err", can_port_id);
    exit(1);
}


void CanPort::set_cache_num(uint8_t num)
{
    port_tdata_clean(MODE_CACHE_NUM, 1);

    prot_tdata.data.raw[0] = num;

    {
        const std::lock_guard<std::mutex> lock(feedback_mutex);
        set_cache_num_flag = 0;
    }
    for (int i = 0; i < 5; i++)
    {
        send();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        const std::lock_guard<std::mutex> lock(feedback_mutex);
        if (set_cache_num_flag != 0)
        {
            PRINT_INFO_G("[CanPort%d] set cache num ok: %d", can_port_id, num);
            return;
        }
    }

    PRINT_ERROR("[CanPort%d] set cache num err: %d", can_port_id, num);
    exit(1);
}


uint16_t CanPort::get_data_len(uint8_t mode, uint16_t num)
{
    // 每个电机槽位占用的字节数由控制模式决定。
    uint8_t motor_one_len = 0;
    switch (mode)
    {
        case MODE_STOP:
        case MODE_BRAKE:
            motor_one_len = 1;
            break;
        case MODE_POSITION:
        case MODE_VELOCITY:
        case MODE_TORQUE:
        case MODE_VOLTAGE:
        case MODE_CURRENT:
            motor_one_len = 2;
            break;
        case MODE_VEL_ACC:
            motor_one_len = 4;
            break;
        case MODE_POS_VEL_TQE:
        case MODE_POS_VEL_ACC:
            motor_one_len = 6;
            break;
        case MODE_POS_VEL_TQE_KP_KD:
            motor_one_len = 10;
            break;
        default:
            motor_one_len = 0;
            PRINT_ERROR("mode %d has been deprecated", mode);
            exit(1);
    }

    // 按 60 字节分段，尾段补齐到协议支持的长度，最后计入数据类型和查询字段。
    uint8_t fdcan_one_len = 60;
    const uint16_t len = motor_one_len * num;
    const uint8_t mul = len / fdcan_one_len;
    const uint8_t rem = len % fdcan_one_len;
    uint8_t rem_len = 0;

    if (rem <= 7)
    {
        rem_len = rem;
    }
    else if (rem <= 11)
    {
        rem_len = 11;
    }
    else if (rem <= 15)
    {
        rem_len = 15;
    }
    else if (rem <= 19)
    {
        rem_len = 19;
    }
    else if (rem <= 23)
    {
        rem_len = 23;
    }
    else if (rem <= 31)
    {
        rem_len = 31;
    }
    else if (rem <= 47)
    {
        rem_len = 47;
    }
    else 
    {
        rem_len = fdcan_one_len;
    }

    return mul * fdcan_one_len + rem_len + 2;
}


void CanPort::motor_tdata_clean(uint8_t cmd)
{
    // 同一模式下可连续填充多个电机槽位，由调用方用 send() 统一发送。
    if (prot_tdata.head.s.cmd != cmd)
    {
        prot_tdata.head.s.head = PROT_HEAD;
        prot_tdata.head.s.cmd = cmd;
        // 槽位以 ID 为索引，长度依最高 ID 计算，也包含中间空缺的槽位。
        prot_tdata.head.s.len = get_data_len(cmd, id_max);

        if (cmd >= MODE_STOP && cmd <= MODE_BRAKE)
        {
            for (int i = 0; i < id_max; i++)
            {
                prot_tdata.data.contr.raw8[i] = 0;
            }
        }
        else
        {
            for (int i = 0; i < id_max; i++)
            {
                prot_tdata.data.contr.raw16[i] = 0x8000;
            }
        }
        prot_tdata.data.contr.data_type = TINT16_NOHDR;
        prot_tdata.data.contr.query = QUERY_MODE_FAULT_POS_VEL_TQE;
    }
}


// 下面的控制接口将参数编码到 id - 1 对应的槽位，串口写入统一由 send() 完成。
void CanPort::position(uint8_t id, float pos)
{
    motor_tdata_clean(MODE_POSITION);
    prot_tdata.data.contr.raw16[id -1] = pos_float2int(pos);
}


void CanPort::velocity(uint8_t id, float vel)
{
    motor_tdata_clean(MODE_VELOCITY);
    prot_tdata.data.contr.raw16[id -1] = vel_float2int(vel);
}


void CanPort::torque(uint8_t id, float tqe)
{
    motor_tdata_clean(MODE_TORQUE);
    prot_tdata.data.contr.raw16[id -1] = tqe_float2int(tqe);
}


void CanPort::vel_acc(uint8_t id, float vel, float acc)
{
    motor_tdata_clean(MODE_VEL_ACC);
    prot_tdata.data.contr.va[id -1].vel = vel_float2int(vel);
    prot_tdata.data.contr.va[id -1].acc = acc_float2int(acc);
}


void CanPort::pos_vel_acc(uint8_t id, float pos, float vel, float acc)
{
    motor_tdata_clean(MODE_POS_VEL_ACC);
    prot_tdata.data.contr.pva[id -1].pos = pos_float2int(pos);
    prot_tdata.data.contr.pva[id -1].vel = vel_float2int(vel);
    prot_tdata.data.contr.pva[id -1].acc = acc_float2int(acc);
}


void CanPort::pos_vel_MAXtqe(uint8_t id, float pos, float vel, float max_tqe)
{   
    motor_tdata_clean(MODE_POS_VEL_TQE);
    prot_tdata.data.contr.pvt[id -1].pos = pos_float2int(pos);
    prot_tdata.data.contr.pvt[id -1].vel = vel_float2int(vel);
    prot_tdata.data.contr.pvt[id -1].tqe = tqe_float2int(max_tqe);
}   


void CanPort::pos_vel_tqe_kp_kd(uint8_t id, float pos, float vel, float tqe, float kp, float kd)
{
    motor_tdata_clean(MODE_POS_VEL_TQE_KP_KD);
    prot_tdata.data.contr.pvtpd[id -1].pos = pos_float2int(pos);
    prot_tdata.data.contr.pvtpd[id -1].vel = vel_float2int(vel);
    prot_tdata.data.contr.pvtpd[id -1].tqe = tqe_float2int(tqe);
    prot_tdata.data.contr.pvtpd[id -1].kp = kp_float2int(kp);
    prot_tdata.data.contr.pvtpd[id -1].kd = kd_float2int(kd);
}


void CanPort::stop(uint8_t id)
{
    motor_tdata_clean(MODE_STOP);
    prot_tdata.data.contr.raw8[id - 1] = 1;
}


void CanPort::stop()
{
    motor_tdata_clean(MODE_STOP);
    for (const auto& it : map_motors_state)
    {
        prot_tdata.data.contr.raw8[it.first - 1] = 1;
    }
}


void CanPort::reset(uint8_t id)
{
    motor_tdata_clean(MODE_RESET);
    prot_tdata.data.contr.raw8[id - 1] = 1;
}


void CanPort::reset()
{
    motor_tdata_clean(MODE_RESET);
    for (auto it : map_motors_state)
    {
        prot_tdata.data.contr.raw8[it.first - 1] = 1;
    }
}


void CanPort::brake(uint8_t id)
{
    motor_tdata_clean(MODE_BRAKE);
    prot_tdata.data.contr.raw8[id - 1] = 1;
}


void CanPort::brake()
{
    motor_tdata_clean(MODE_BRAKE);
    for (auto it : map_motors_state)
    {
        prot_tdata.data.contr.raw8[it.first - 1] = 1;
    }
}


void CanPort::request_motor_version()
{
    port_tdata_clean(MODE_MOTOR_VERSION, 0);
    send();
}


void CanPort::request_motor_state()
{
    // 状态查询会立即发送。接收线程随后把应答解码到状态缓存。
    port_tdata_clean(MODE_MOTOR_STATE, 2);
    prot_tdata.data.contr.data_type = TINT16_NOHDR;
    prot_tdata.data.contr.query = QUERY_MODE_FAULT_POS_VEL_TQE;
    send();
}


void CanPort::request_zero_pos_reset()
{
    port_tdata_clean(MODE_MOTOR_POS_RESET, id_max);

    for (const auto& it : map_motors_state)
    {
        prot_tdata.data.raw[it.first - 1] = 1;
    }

    send();
}

uint8_t CanPort::motor_zero_pos_reset()
{
    // 先停机并等待，再请求重新标定零位。
    stop();
    send();
    send();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    std::vector<uint8_t> failed_id_list;
    {
        const std::lock_guard<std::mutex> lock(feedback_mutex);
        for (auto& it : map_motors_state)
        {
            it.second.flag = 0;
        }
    }

    // 以各电机的应答标志判断是否需要重试。
    for (int i = 0; i < 10; i++)
    {
        request_zero_pos_reset();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        const std::lock_guard<std::mutex> lock(feedback_mutex);
        failed_id_list.clear();
        for (const auto& it : map_motors_state)
        {
            if (it.second.flag == 0)
            {
                failed_id_list.push_back(it.first);
            }
        }

        if (failed_id_list.size() == 0)
        {
            PRINT_INFO_G("[CanPort%d] motor zero pos reset ok, %zu motor(s)", can_port_id, map_motors_state.size());
            return 0;
        }
    }

    PRINT_ERROR("[CanPort%d] motor zero pos reset err, %zu motor(s) failed:", can_port_id, failed_id_list.size());
    for (auto it : failed_id_list)
    {
        PRINT_ERROR("  motor[%d]", it);
    }

    return 1;
}


void CanPort::check_motor_version()
{
    std::vector<uint8_t> failed_id_list;

    for (int i = 0; i < 100; i++)
    {
        request_motor_version();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

        const std::lock_guard<std::mutex> lock(feedback_mutex);
        failed_id_list.clear();
        for (auto it : map_motors_state)
        {
            if (it.second.fw_version.data32 == 0)
            {
                failed_id_list.push_back(it.first);
            }
        }

        if (failed_id_list.size() == 0)
        {
            return;
        }
    }

}


void CanPort::request_motor_model()
{
    port_tdata_clean(MODE_MOTOR_MODEL, 0);
    send();
}


void CanPort::check_motor_model()
{
    std::vector<uint8_t> failed_id_list;

    for (int i = 0; i < 100; i++)
    {
        request_motor_model();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

        const std::lock_guard<std::mutex> lock(feedback_mutex);
        failed_id_list.clear();
        for (auto it : map_motors_state)
        {
            if (it.second.fw_version.data32 == 0 || it.second.model.size() == 0)
            {
                failed_id_list.push_back(it.first);
            }
        }

        if (failed_id_list.size() == 0)
        {
            for (auto it : map_motors_state)
            {
                PRINT_INFO("[CanPort%d] motor[%d] fw version: v%d.%d.%d, model: %s", can_port_id, it.first,
                    it.second.fw_version.major, it.second.fw_version.minor, it.second.fw_version.patch,
                    it.second.model.c_str());
            }
            return;
        }
    }

    const std::lock_guard<std::mutex> lock(feedback_mutex);
    PRINT_ERROR("[CanPort%d] motor fw version/model check err, %zu motor(s) failed:", can_port_id, failed_id_list.size());
    for (auto id : failed_id_list)
    {
        const auto& motor = map_motors_state.at(id);
        PRINT_ERROR("[CanPort%d] motor[%d] fw version: v%d.%d.%d, model: %s", can_port_id, id,
            motor.fw_version.major, motor.fw_version.minor, motor.fw_version.patch,
            motor.model.c_str());
    }
}


motor_state_t *CanPort::get_motor_state(uint8_t id)
{
    auto it = map_motors_state.find(id);
    if (it == map_motors_state.end())
    {
        PRINT_ERROR("[CanPort%d] motor[%d] not found", can_port_id, id);
        return nullptr;
    }

    return &(it->second);
}


bool CanPort::get_motor_state(uint8_t id, motor_state_t& state)
{
    const std::lock_guard<std::mutex> lock(feedback_mutex);
    const auto it = map_motors_state.find(id);
    if (it == map_motors_state.end())
    {
        return false;
    }
    state = it->second;
    return true;
}


fdcan_state_s *CanPort::get_can_port_state()
{
    return &can_port_state;
}


fdcan_state_s CanPort::copy_can_port_state()
{
    const std::lock_guard<std::mutex> lock(feedback_mutex);
    return can_port_state;
}


version_s CanPort::get_sdk_version(void)
{
    return sdk_version;
}


version_s CanPort::get_comm_version(void)
{
    const std::lock_guard<std::mutex> lock(feedback_mutex);
    return comm_version;
}


void CanPort::send()
{
    (void)send_checked();
}

bool CanPort::send_checked()
{
    // 帧头的命令与长度字段和载荷分别计算 CRC。
    prot_tdata.head.s.crc_head = crc8_ccitt(&(prot_tdata.head.raw[1]), 3);
    prot_tdata.head.s.crc_data = crc8_ccitt(&(prot_tdata.data.raw[0]), prot_tdata.head.s.len);

    #if 0
    uint8_t *byte_ptr = (uint8_t *)&prot_tdata.head.s.head;
    printf("send:\n");
    for (size_t i = 0; i < prot_tdata.head.s.len + 6; i++)
    {
        printf("0x%.2X ", byte_ptr[i]);
    }
    printf("\n\n");
    #endif

#ifdef CANPORT_LOG_PATH
    {
        std::lock_guard<std::mutex> lock(canport_log_mutex[can_port_id]);
        if (canport_log_file[can_port_id] != nullptr)
        {
            uint8_t *byte_ptr = (uint8_t *)&prot_tdata.head.s.head;
            std::fprintf(canport_log_file[can_port_id], "[CanPort%d] tx:", can_port_id);
            for (size_t i = 0; i < prot_tdata.head.s.len + sizeof(prot_head_s); i++)
            {
                std::fprintf(canport_log_file[can_port_id], " 0x%.2X", byte_ptr[i]);
            }
            std::fprintf(canport_log_file[can_port_id], "\n");
            std::fflush(canport_log_file[can_port_id]);
        }
    }
#endif

    try
    {
        if(ser_dev.isOpen())
        {
            const auto size = prot_tdata.head.s.len + sizeof(prot_head_s);
            return ser_dev.write((const uint8_t *)&prot_tdata.head.s.head, size) == size;
        }
    }
    catch(const std::exception& e)
    {
        PRINT_ERROR("[CanPort%d] serial send err: %s", can_port_id, e.what());
        close_serial_safely();
    }
    return false;
}


void CanPort::recv()
{
    prot_comm2cdc_s prot_rdata = {0};

    // 串口接收线程搜索帧首，再按校验通过的帧头所给长度读取载荷。
    while (!stop_recv.load() && ser_dev.isOpen())
    {
        prot_rdata.head.s.head = 0;
        prot_rdata.head.s.cmd = 0;
        prot_rdata.head.s.len = 0;
        try
        {
            const size_t head_bytes = ser_dev.read(&prot_rdata.head.raw[0], 1);
            const std::chrono::steady_clock::time_point time = std::chrono::steady_clock::now();
            // 某电机 200 ms 未更新时，用约定的位置值 999 标记反馈超时。
            {
                const std::lock_guard<std::mutex> lock(feedback_mutex);
                for (auto &it : map_motors_state)
                {
                    if (time - it.second.time >= std::chrono::milliseconds(200))
                    {
                        it.second.position = 999.0f;
                        it.second.time = time;
                    }
                }
            }

            if (head_bytes != 1 || prot_rdata.head.s.head != PROT_HEAD)
            {
                continue;
            }

            if (ser_dev.read(&prot_rdata.head.raw[1], 4) != 4)
            {
                continue;
            }
            if (prot_rdata.head.s.crc_head != crc8_ccitt(&prot_rdata.head.raw[1], 3))
            {
                continue;
            }

            const uint16_t payload_len = prot_rdata.head.s.len;
            if (payload_len < sizeof(fdcan_state_s) || payload_len > PROT_DATA_LEN)
            {
                continue;
            }

            const size_t body_bytes = static_cast<size_t>(payload_len) + 1;
            if (ser_dev.read(&prot_rdata.head.raw[5], body_bytes) != body_bytes)
            {
                continue;
            }
            if (prot_rdata.head.s.crc_data != crc8_ccitt(&prot_rdata.data.raw[0], payload_len))
            {
                continue;
            }

            #if 0
            printf("cmd %02X, len = %d   ", prot_rdata.head.s.cmd, payload_len);
            for (int i = 0; i < payload_len; i++)
            {
                printf("0x%02X ", prot_rdata.data.raw[i]);
            }
            printf("\n");
            #endif

            #ifdef CANPORT_LOG_PATH
            {
                std::lock_guard<std::mutex> lock(canport_log_mutex[can_port_id]);
                if (canport_log_file[can_port_id] != nullptr)
                {
                    uint8_t *byte_ptr = (uint8_t *)&prot_rdata.head.s.head;
                    std::fprintf(canport_log_file[can_port_id], "[CanPort%d] rx:", can_port_id);
                    for (size_t i = 0; i < static_cast<size_t>(payload_len) + sizeof(prot_head_s); i++)
                    {
                        std::fprintf(canport_log_file[can_port_id], " 0x%.2X", byte_ptr[i]);
                    }
                    std::fprintf(canport_log_file[can_port_id], "\n");
                    std::fflush(canport_log_file[can_port_id]);
                }
            }
            #endif

            // 通信板应答携带 FDCAN 状态，先保存通道状态，再分派命令应答。
            const auto port_state = prot_rdata.data.s.fdcan_state;
            {
                const std::lock_guard<std::mutex> lock(feedback_mutex);
                can_port_state = port_state;
            }
            if (port_state.fault > FDCAN_STATUS_ERROR_WARNING || port_state.fault == FDCAN_STATUS_UNKNOWN)
            {
                PRINT_ERROR("[CanPort%d] FDCAN fault: %d, rx_err: %d, tx_err: %d", can_port_id, port_state.fault, port_state.rx_err_num, port_state.tx_err_num);
            }
            else if (port_state.fault == FDCAN_STATUS_ERROR_WARNING)
            {
                PRINT_INFO("[CanPort%d] FDCAN warning, fault: %d, rx_err: %d, tx_err: %d", can_port_id, port_state.fault, port_state.rx_err_num, port_state.tx_err_num);
            }

            const size_t data_len = static_cast<size_t>(payload_len) - sizeof(fdcan_state_s);
            const std::lock_guard<std::mutex> lock(feedback_mutex);
            switch (prot_rdata.head.s.cmd)
            {
            case MODE_COMM_VERSION:
                if (data_len >= 3)
                {
                    comm_version.major = prot_rdata.data.s.version.major;
                    comm_version.minor = prot_rdata.data.s.version.minor;
                    comm_version.patch = prot_rdata.data.s.version.patch;
                }
                break;
            case MODE_COMM_INIT:
                if (data_len >= 1)
                {
                    comm_init_flag = prot_rdata.data.s.raw[0];
                }
                break;
            case MODE_CACHE_NUM:
                if (data_len >= 1)
                {
                    set_cache_num_flag = prot_rdata.data.s.raw[0];
                }
                break;
            case MODE_MOTOR_STATE:
                if (data_len >= 1)
                {
                    switch (prot_rdata.data.s.motor_state.query)
                    {
                    case QUERY_MODE_FAULT_POS_VEL_TQE:
                    {
                        // 扣除查询类型和通道状态字段，按条目长度计算本帧电机数，并限制在数组容量内。
                        constexpr size_t kMaxMfpvt =
                            sizeof(prot_rdata.data.s.motor_state.mfpvt) / sizeof(prot_rdata.data.s.motor_state.mfpvt[0]);
                        const size_t count = std::min(
                            (data_len - 1) / sizeof(query_mode_fault_pos_vel_tqe_t), kMaxMfpvt);
                        for (size_t i = 0; i < count; i++)
                        {
                            auto it = map_motors_state.find(prot_rdata.data.s.motor_state.mfpvt[i].id);
                            if (it != map_motors_state.end())
                            {
                                it->second.mode = prot_rdata.data.s.motor_state.mfpvt[i].mode;
                                it->second.fault = prot_rdata.data.s.motor_state.mfpvt[i].fault;

                                it->second.position = pos_int2float(prot_rdata.data.s.motor_state.mfpvt[i].pos);
                                it->second.velocity = vel_int2float(prot_rdata.data.s.motor_state.mfpvt[i].vel);
                                it->second.torque = tqe_int2float(prot_rdata.data.s.motor_state.mfpvt[i].tqe);
                                it->second.num++;
                                it->second.time = std::chrono::steady_clock::now();
                            }
                        }
                        break;
                    }
                    }
                }
                break;
            case MODE_MOTOR_VERSION:
            {
                constexpr size_t kMaxVersions =
                    sizeof(prot_rdata.data.s.motor_version) / sizeof(prot_rdata.data.s.motor_version[0]);
                const size_t count = std::min(data_len / sizeof(prot_motor_version_t), kMaxVersions);
                for (size_t i = 0; i < count; i++)
                {
                    auto it = map_motors_state.find(prot_rdata.data.s.motor_version[i].id);
                    if (it != map_motors_state.end())
                    {
                        it->second.fw_version.major = prot_rdata.data.s.motor_version[i].major;
                        it->second.fw_version.minor = prot_rdata.data.s.motor_version[i].minor;
                        it->second.fw_version.patch = prot_rdata.data.s.motor_version[i].patch;
                    }
                }
                break;
            }
            case MODE_MOTOR_MODEL:
            {
                constexpr size_t kMaxModels =
                    sizeof(prot_rdata.data.s.motor_model) / sizeof(prot_rdata.data.s.motor_model[0]);
                const size_t count = std::min(data_len / sizeof(prot_motor_model_t), kMaxModels);
                for (size_t i = 0; i < count; i++)
                {
                    auto it = map_motors_state.find(prot_rdata.data.s.motor_model[i].id);
                    if (it != map_motors_state.end())
                    {
                        const size_t model_len = std::min<size_t>(
                            prot_rdata.data.s.motor_model[i].len,
                            sizeof(prot_rdata.data.s.motor_model[i].data));
                        it->second.model = std::string(prot_rdata.data.s.motor_model[i].data, model_len);
                    }
                }
                break;
            }
            case MODE_MOTOR_POS_RESET:
            {
                constexpr size_t kMaxFlags =
                    sizeof(prot_rdata.data.s.motor_flag) / sizeof(prot_rdata.data.s.motor_flag[0]);
                const size_t count = std::min(data_len / sizeof(prot_motor_flag_t), kMaxFlags);
                for (size_t i = 0; i < count; i++)
                {
                    auto it = map_motors_state.find(prot_rdata.data.s.motor_flag[i].id);
                    if (it != map_motors_state.end())
                    {
                        it->second.flag = !prot_rdata.data.s.motor_flag[i].flag;
                    }
                }
                break;
            }
            default:
                break;
            }
        }
        catch(const std::exception& e)
        {
            close_serial_safely();
        }
    }
}
