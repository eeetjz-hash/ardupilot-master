/**
 * @file mode_auto.cpp
 * @brief ArduPlane自动飞行模式实现
 * @details 此文件包含ArduPlane自动飞行模式的实现，处理任务执行、起飞、着陆以及
 *          四轴混合机(QuadPlane)特定行为。
 * @author ArduPilot开发团队
 */
#include "mode.h"
#include "Plane.h"

/**
 * @brief 进入自动(AUTO)飞行模式
 * @return 模式进入成功返回true，否则返回false
 * @details 初始化自动模式状态，检查任务有效性，并处理特殊条件
 *          如四轴混合机过渡和看门狗恢复。
 */
bool ModeAuto::_enter()
{
#if HAL_QUADPLANE_ENABLED
    /**
     * 检查是否应拒绝进入自动模式，因为在guided_wait_takeoff状态下缺少起飞指令
     * 这是为了确保从GUIDED模式切换到AUTO模式时的飞行安全
     */
    if (plane.previous_mode == &plane.mode_guided &&
        quadplane.guided_wait_takeoff_on_mode_enter) {
        if (!plane.mission.starts_with_takeoff_cmd()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Takeoff waypoint required");
            quadplane.guided_wait_takeoff = true;
            return false;
        }
    }
    
    /**
     * 根据四轴混合机配置设置VTOL模式
     * 当四轴混合机可用且启用值为2时，设置为VTOL模式
     */
    if (plane.quadplane.available() && plane.quadplane.enable == 2) {
        plane.auto_state.vtol_mode = true;
    } else {
        plane.auto_state.vtol_mode = false;
    }
#else
    // 非四轴混合机配置，强制设置为非VTOL模式
    plane.auto_state.vtol_mode = false;
#endif
    
    // 初始化航点位置为当前位置
    plane.next_WP_loc = plane.prev_WP_loc = plane.current_loc;
    
    /**
     * 开始或恢复任务，基于MIS_AUTORESET参数
     * 开始或恢复任务，基于MIS_AUTORESET
     */
    plane.mission.start_or_resume();

    /**
     * 处理看门狗恢复（如果需要）
     * 当看门狗被触发时，可以恢复到之前执行的航点
     */
    if (hal.util->was_watchdog_armed()) {
        if (hal.util->persistent_data.waypoint_num != 0) {
            gcs().send_text(MAV_SEVERITY_INFO, "Watchdog: resume WP %u", hal.util->persistent_data.waypoint_num);
            plane.mission.set_current_cmd(hal.util->persistent_data.waypoint_num);
            hal.util->persistent_data.waypoint_num = 0;
        }
    }

#if HAL_SOARING_ENABLED
    // 初始化滑翔控制器用于巡航飞行
    plane.g2.soaring_controller.init_cruising();
#endif

    return true;
}

/**
 * @brief 退出自动(AUTO)飞行模式
 * @details 停止任务执行，根据需要重新开始着陆序列，
 *          并重置自动飞行状态计时器。
 */
void ModeAuto::_exit()
{
    if (plane.mission.state() == AP_Mission::MISSION_RUNNING) {
        plane.mission.stop();

        /**
         * 确定是否应该重新开始着陆序列
         * 当当前指令是着陆指令时，通常需要重新开始着陆
         */
        bool restart = plane.mission.get_current_nav_cmd().id == MAV_CMD_NAV_LAND;
#if HAL_QUADPLANE_ENABLED
        // 对于四轴混合机的VTOL着陆，不需要重新开始着陆序列
        if (plane.quadplane.is_vtol_land(plane.mission.get_current_nav_cmd().id)) {
            restart = false;
        }
#endif
        if (restart) {
            plane.landing.restart_landing_sequence();
        }
    }
    
    // 重置自动飞行计时器
    plane.auto_state.started_flying_in_auto_ms = 0;
}

/**
 * @brief 更新自动(AUTO)飞行模式状态
 * @details 自动模式的主更新函数，处理任务执行、
 *          特殊命令处理（起飞、着陆）和四轴混合机特定行为。
 */
void ModeAuto::update()
{
    if (plane.mission.state() != AP_Mission::MISSION_RUNNING) {
        /**
         * 处理任务未运行的情况 - 这可能发生在：
         * restart_landing_sequence()返回false，这种情况只会在以下情况发生：
         * 当不在执行NAV_LAND指令或没有前一个导航点时调用restart_landing_sequence()
         * 在这种情况下，切换到RTL模式确保安全
         */
        plane.set_mode(plane.mode_rtl, ModeReason::MISSION_END);
        gcs().send_text(MAV_SEVERITY_INFO, "Aircraft in auto without a running mission");
        return;
    }

    uint16_t nav_cmd_id = plane.mission.get_current_nav_cmd().id;

#if HAL_QUADPLANE_ENABLED
    // 处理四轴混合机VTOL自动控制
    if (plane.quadplane.in_vtol_auto()) {
        plane.quadplane.control_auto();
        return;
    }
#endif

#if AP_PLANE_GLIDER_PULLUP_ENABLED
    // 处理滑翔机拉起机动
    if (pullup.in_pullup()) {
        return;
    }
#endif

    /**
     * 处理不同的导航命令
     * 根据当前航点指令类型计算不同的控制参数
     */
    if (nav_cmd_id == MAV_CMD_NAV_TAKEOFF ||
        (nav_cmd_id == MAV_CMD_NAV_LAND && plane.flight_stage == AP_FixedWing::FlightStage::ABORT_LANDING)) {
        // 起飞计算 - 设置起飞阶段的滚转、俯仰和油门
        plane.takeoff_calc_roll();
        plane.takeoff_calc_pitch();
        plane.takeoff_calc_throttle();
    } else if (nav_cmd_id == MAV_CMD_NAV_LAND) {
        // 着陆计算 - 设置着陆阶段的导航参数
        plane.calc_nav_roll();
        plane.calc_nav_pitch();

        // 允许着陆过程限制滚转角度范围，增强着陆稳定性
        plane.nav_roll_cd = plane.landing.constrain_roll(plane.nav_roll_cd, plane.g.level_roll_limit*100UL);

        if (plane.landing.is_throttle_suppressed()) {
            // 如着陆被认为已完成，则始终不允许油门，无论着陆类型如何
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        } else {
            plane.calc_throttle();
        }
#if AP_SCRIPTING_ENABLED
    } else if (nav_cmd_id == MAV_CMD_NAV_SCRIPT_TIME) {
        // NAV_SCRIPTING 有期望的滚转和俯仰率以及期望的油门
        // 脚本控制模式下保持当前姿态
        plane.nav_roll_cd = ahrs.roll_sensor;
        plane.nav_pitch_cd = ahrs.pitch_sensor;
#endif
    } else {
        // 正常自动飞行（非起飞或着陆）
        // 对于非高度变化指令，清除航向保持状态
        if (nav_cmd_id != MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT) {
            plane.steer_state.hold_course_cd = -1;
        }
        // 计算导航控制参数
        plane.calc_nav_roll();
        plane.calc_nav_pitch();
        plane.calc_throttle();
    }
}

/**
 * @brief 更新任务导航
 * @details 更新当前任务航点并处理导航逻辑
 *          仅当家位置已设置时执行。
 */
void ModeAuto::navigate()
{
    // 确保家位置已设置，避免在未设置家位置时执行导航
    if (AP::ahrs().home_is_set()) {
        plane.mission.update();
    }
}

/**
 * @brief 检查模式是否执行自动导航
 * @return 如果自动导航处于活动状态则返回true（在脚本执行期间为false）
 * @details 确定模式是否应该自动处理导航。
 */
bool ModeAuto::does_auto_navigation() const
{
#if AP_SCRIPTING_ENABLED
   // 脚本执行期间禁用自动导航，由脚本控制
   return (!plane.nav_scripting_active());
#endif
   return true;
}

/**
 * @brief 检查模式是否执行自动油门控制
 * @return 如果自动油门处于活动状态则返回true（在脚本执行期间为false）
 * @details 确定模式是否应该自动处理油门。
 */
bool ModeAuto::does_auto_throttle() const
{
#if AP_SCRIPTING_ENABLED
   // 脚本执行期间禁用自动油门控制，由脚本控制
   return (!plane.nav_scripting_active());
#endif
   return true;
}

/**
 * @brief 自动模式的预启动检查
 * @param[in] buflen 错误消息缓冲区的长度
 * @param[out] buffer 存储错误消息的缓冲区
 * @return 预启动检查通过返回true，否则返回false
 * @details 验证飞机是否可以在AUTO模式下启动，
 *          对四轴混合机配置进行特殊检查。
 */
bool ModeAuto::_pre_arm_checks(size_t buflen, char *buffer) const
{
#if HAL_QUADPLANE_ENABLED
    // 四轴混合机特定的启动前检查
    if (plane.quadplane.enabled()) {
        // 检查是否仅允许在Q模式或自动起飞模式下启动
        if (plane.quadplane.option_is_set(QuadPlane::Option::ONLY_ARM_IN_QMODE_OR_AUTO) &&
                !plane.quadplane.is_vtol_takeoff(plane.mission.get_current_nav_cmd().id)) {
            hal.util->snprintf(buffer, buflen, "not in VTOL takeoff");
            return false;
        }
        // 确保任务以起飞指令开始，保证安全启动
        if (!plane.mission.starts_with_takeoff_cmd()) {
            hal.util->snprintf(buffer, buflen, "missing takeoff waypoint");
            return false;
        }
    }
#endif
    // 注意：这绕过了基类检查
    return true;
}

/**
 * @brief 检查飞机是否处于着陆状态
 * @return 如果飞行阶段设置为LAND则返回true
 * @details 确定飞机当前是否处于着陆阶段。
 */
bool ModeAuto::is_landing() const
{
    return (plane.flight_stage == AP_FixedWing::FlightStage::LAND);
}

/**
 * @brief 自动模式的主运行循环
 * @details 处理特殊情况如滑翔机拉起和高度等待命令，
 *          否则运行基类Mode::run()实现。
 */
void ModeAuto::run()
{
#if AP_PLANE_GLIDER_PULLUP_ENABLED
    // 处理滑翔机拉起机动
    if (pullup.in_pullup()) {
        pullup.stabilize_pullup();
        return;
    }
#endif
    
    // 处理高度等待命令
    if (plane.mission.get_current_nav_cmd().id == MAV_CMD_NAV_ALTITUDE_WAIT) {
        /**
         * 处理高度等待命令 - 摆动舵机并将油门设置为微调位置
         * 这通常用于特定任务中的悬停或等待操作
         */
        wiggle_servos();

        // 设置所有油门通道为零
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleLeft, 0.0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleRight, 0.0);

        // 将油门通道设置为微调位置
        SRV_Channels::set_output_to_trim(SRV_Channel::k_throttle);
        SRV_Channels::set_output_to_trim(SRV_Channel::k_throttleLeft);
        SRV_Channels::set_output_to_trim(SRV_Channel::k_throttleRight);

        // 放松姿态控制，减少不必要的控制输入
        reset_controllers();

    } else {
        // 正常飞行，运行基类方法
        Mode::run();
    }
}