//! m20_joint_state: the Lynx M20's `/JOINTS_DATA_10HZ` (drdds/msg/JointsData, published by the
//! vendor's stack on DDS domain 0) as `joint_states` (sensor_msgs/JointState) in M20.urdf's
//! joint names and convention, which is what robot_state_publisher needs to put the 16 leg and
//! wheel links on /tf. The conversion is the vendor's own (conversion.rs).
//!
//! The vendor publishes the same readings twice: `/JOINTS_DATA` at ~190 Hz, for its own
//! controller, and `/JOINTS_DATA_10HZ`, the same message 10 times a second. The leg links' TF
//! is for looking at, so this node reads the slow one (`joints_topic`).
//!
//! The same reading is also published as `motor_states_low_rate` (syncai_common/MotorStates),
//! which syncai_robot_state nests into RobotState.motor_status for the console. On the G23 that
//! topic is syncai_driver_manager's; the M20's gait bridge has no joint telemetry, and this node
//! already holds the vendor's reading, so it is published here. `error` is 0 for every motor:
//! the vendor's `status_word` is not decoded yet (its bits are undocumented in sdk_deploy), and a
//! raw word passed through would read as a fault on the console.
//!
//! Started by syncai_bringup's bringup.launch.py for `robot_model: m20`, in the `<robot_id>`
//! namespace, so it publishes `/<robot_id>/joint_states` beside that robot_state_publisher.

mod conversion;

use std::sync::Arc;

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as TimeMsg;
use ros_env::drdds::msg::JointsData;
use ros_env::sensor_msgs::msg::JointState;
use ros_env::std_msgs::msg::Header;
use ros_env::syncai_common::msg::{MotorState, MotorStates};

use conversion::{Calibration, JOINT_COUNT, JOINT_NAMES, directed};

/// What the subscription callback owns.
struct Bridge {
    publisher: Publisher<JointState>,
    motor_publisher: Publisher<MotorStates>,
    clock: Clock,
    logger: Logger,
    /// Fixed by the first reading (conversion.rs has why)
    calibration: Option<Calibration>,
    /// Minimum time between two publications, ns; 0 = every reading
    min_period_ns: i64,
    last_publish_ns: Option<i64>,
    topic: Arc<str>,
    /// The watchdog's; None = off
    reading_timeout: Option<std::time::Duration>,
    /// Steady time, so a clock jump never fires the watchdog
    last_reading: std::time::Instant,
    got_reading: bool,
}

impl Bridge {
    fn on_reading(&mut self, msg: JointsData) {
        // Before the rate cap: a reading dropped there still shows the subscription is matched
        self.last_reading = std::time::Instant::now();
        self.got_reading = true;

        let now_ns = self.clock.now().nsec;
        if let Some(last) = self.last_publish_ns {
            if now_ns - last < self.min_period_ns {
                return;
            }
        }

        let joints = &msg.data.joints_data;
        let field = |f: fn(&ros_env::drdds::msg::JointData) -> f32| -> [f64; JOINT_COUNT] {
            std::array::from_fn(|i| f64::from(f(&joints[i])))
        };
        let raw_position = field(|j| j.position);
        if raw_position.iter().any(|p| !p.is_finite()) {
            log_warn!(
                self.logger.throttle(std::time::Duration::from_secs(5)),
                "non-finite joint position in a JointsData reading, dropped"
            );
            return;
        }

        let calibration = self.calibration.get_or_insert_with(|| {
            let cal = Calibration::from_first_reading(&raw_position);
            let wrapped = cal.wrapped_joints();
            if wrapped.is_empty() {
                log_info!(
                    &self.logger,
                    "first JointsData reading; vendor offsets as they are"
                );
            } else {
                log_warn!(
                    &self.logger,
                    "first JointsData reading; offset moved a full turn for {wrapped:?} \
                     (the vendor's start-up correction)"
                );
            }
            cal
        });

        let position = calibration.positions(&raw_position);
        let velocity = directed(&field(|j| j.velocity));
        let effort = directed(&field(|j| j.torque));

        let out = JointState {
            // Our clock, not the message's: the vendor stamps with its own computer's uptime
            // (seconds since its boot), which robot_state_publisher would put on every leg
            // transform, and no TF lookup on our clock would ever reach them.
            header: Header {
                stamp: stamp(now_ns),
                frame_id: String::new(),
            },
            name: JOINT_NAMES.iter().map(|n| n.to_string()).collect(),
            position: position.to_vec(),
            velocity: velocity.to_vec(),
            effort: effort.to_vec(),
        };
        if let Err(e) = self.publisher.publish(out) {
            log_error!(
                self.logger.throttle(std::time::Duration::from_secs(5)),
                "publish joint_states failed: {e}"
            );
            return;
        }
        self.last_publish_ns = Some(now_ns);

        // The same reading as the console's motor table, in the same joint convention.
        // Nanoseconds on our clock, as syncai_driver_manager stamps it on the G23
        // (MotorStates.msg); syncai_robot_state converts to seconds when it nests it.
        let motors = MotorStates {
            timestamp: u64::try_from(now_ns).unwrap_or(0),
            states: (0..JOINT_COUNT)
                .map(|i| MotorState {
                    name: JOINT_NAMES[i].to_string(),
                    q: position[i] as f32,
                    dq: velocity[i] as f32,
                    ddq: 0.0,
                    tau_est: effort[i] as f32,
                    // The motor's winding temperature, °C; the driver's own is driver_temp
                    temperature: celsius_i8(joints[i].motion_temp),
                    // Not decoded yet (module doc): 0 = no fault reported
                    error: 0,
                })
                .collect(),
        };
        if let Err(e) = self.motor_publisher.publish(motors) {
            log_error!(
                self.logger.throttle(std::time::Duration::from_secs(5)),
                "publish motor_states_low_rate failed: {e}"
            );
        }
    }
}

impl Bridge {
    /// Ends the process for the launch file's `respawn` once no reading has come for
    /// `reading_timeout`. A process whose subscription never matched the vendor's writer stays
    /// that way, and a new one (a new DDS participant) matches; a new reader in this one may not.
    fn check_reading(&self) {
        let Some(timeout) = self.reading_timeout else {
            return;
        };
        let silent = self.last_reading.elapsed();
        if silent <= timeout {
            return;
        }
        let since = if self.got_reading {
            "the last reading"
        } else {
            "start"
        };
        log_error!(
            &self.logger,
            "no JointsData on {} for {:.1} s since {since}; exiting so the launch file can \
             respawn the node",
            self.topic,
            silent.as_secs_f64()
        );
        std::process::exit(1);
    }
}

/// MotorState.temperature is an int8: rounded and clamped, and a non-finite reading as 0.
fn celsius_i8(t: f32) -> i8 {
    if t.is_finite() {
        t.round().clamp(f32::from(i8::MIN), f32::from(i8::MAX)) as i8
    } else {
        0
    }
}

fn stamp(nsec: i64) -> TimeMsg {
    TimeMsg {
        sec: i32::try_from(nsec.div_euclid(1_000_000_000)).unwrap_or(i32::MAX),
        nanosec: u32::try_from(nsec.rem_euclid(1_000_000_000)).unwrap_or(0),
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("m20_joint_state")?;

    let input: ReadOnlyParameter<Arc<str>> = node
        .declare_parameter("joints_topic")
        // Absolute: the vendor publishes with no namespace, from its own computers, and a
        // relative name would resolve to /<robot_id>/JOINTS_DATA_10HZ, where nothing ever
        // arrives. The 10 Hz topic, not /JOINTS_DATA (the same message from the same writer at
        // ~190 Hz; the default until 2026-11-24): reading that one meant taking 193 messages a
        // second off the robot's LAN to throw nine in ten away below, 5.5 % of a core on
        // robot01 for 19 Hz of joint_states. The price is leg TF at 10 Hz, half of what
        // robot_state_publisher would pass on. Name /JOINTS_DATA again for a consumer that
        // needs the legs faster than that.
        .default(Arc::<str>::from("/JOINTS_DATA_10HZ"))
        .description("the vendor's drdds/msg/JointsData topic")
        .read_only()?;
    let rate: ReadOnlyParameter<f64> = node
        .declare_parameter("publish_rate")
        // A cap for a fast joints_topic only: the default /JOINTS_DATA_10HZ is under it, so
        // every one of its readings is published. /JOINTS_DATA arrives at ~190 Hz; the leg
        // links' TF is for looking at, and every message here is one robot_state_publisher
        // turns into 16 transforms on /tf. 20 = robot_state_publisher's own publish_frequency
        // default, which caps its moving transforms: at 50 (until 2026-11-24) more than half
        // the joint_states were converted and published only to be dropped there (robot01:
        // 44 Hz in, ~15-20 Hz of /tf out). Raise the two together.
        .default(20.0)
        .range(ParameterRange {
            lower: Some(0.0),
            upper: None,
            step: None,
        })
        .description("joint_states publications per second at most; 0 = one per reading")
        .read_only()?;
    let reading_timeout: ReadOnlyParameter<f64> = node
        .declare_parameter("reading_timeout")
        // 50 readings of the 10 Hz topic. Exiting relies on bringup.launch.py's respawn:
        // change the two together.
        .default(5.0)
        .range(ParameterRange {
            lower: Some(0.0),
            upper: None,
            step: None,
        })
        .description("seconds without a reading before the node exits for respawn; 0 = never")
        .read_only()?;

    let rate = rate.get();
    let min_period_ns = if rate > 0.0 { (1e9 / rate) as i64 } else { 0 };
    let topic = input.get();
    let reading_timeout = reading_timeout.get();
    let reading_timeout =
        (reading_timeout > 0.0).then(|| std::time::Duration::from_secs_f64(reading_timeout));

    let bridge = Bridge {
        // Reliable: robot_state_publisher's subscription matches it whatever its own QoS
        publisher: node.create_publisher("joint_states".keep_last(10).reliable())?,
        // SensorData, as syncai_driver_manager publishes it on the G23 and syncai_robot_state
        // subscribes; at joint_states' rate (the 10 Hz joints_topic), under the G23's 20 Hz
        motor_publisher: node.create_publisher("motor_states_low_rate".sensor_data_qos())?,
        clock: node.get_clock(),
        logger: node.logger().clone(),
        calibration: None,
        min_period_ns,
        last_publish_ns: None,
        topic: topic.clone(),
        reading_timeout,
        last_reading: std::time::Instant::now(),
        got_reading: false,
    };
    let worker = node.create_worker(bridge);
    // Best effort, keep last: matches the vendor's reliable / transient-local writer, and a
    // reading that comes late is worth less than the next one
    let _subscription = worker.create_subscription(
        (&*topic).sensor_data_qos(),
        |bridge: &mut Bridge, msg: JointsData| bridge.on_reading(msg),
    )?;
    let _watchdog = worker
        .create_timer_repeating(std::time::Duration::from_secs(1), |bridge: &mut Bridge| {
            bridge.check_reading()
        })?;
    log_info!(
        node.logger(),
        "{topic} -> joint_states + motor_states_low_rate at <= {rate} Hz ({} joints), \
         reading watchdog {}",
        JOINT_COUNT,
        reading_timeout.map_or("off".to_string(), |t| format!("{:.1} s", t.as_secs_f64()))
    );

    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
