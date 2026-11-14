#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "hexapod_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__hexapod_interfaces__msg__MotorCommand() -> *const std::ffi::c_void;
}

#[link(name = "hexapod_interfaces__rosidl_generator_c")]
extern "C" {
    fn hexapod_interfaces__msg__MotorCommand__init(msg: *mut MotorCommand) -> bool;
    fn hexapod_interfaces__msg__MotorCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MotorCommand>, size: usize) -> bool;
    fn hexapod_interfaces__msg__MotorCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MotorCommand>);
    fn hexapod_interfaces__msg__MotorCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MotorCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<MotorCommand>) -> bool;
}

// Corresponds to hexapod_interfaces__msg__MotorCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Logical joint name, for example lf_coxa_joint. Hardware CAN IDs stay hidden
/// below this ROS-facing boundary.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MotorCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_name: rosidl_runtime_rs::String,

    /// MIT-style servo command fields.
    pub position: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub velocity: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub effort: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub kp: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub kd: f64,

}



impl Default for MotorCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !hexapod_interfaces__msg__MotorCommand__init(&mut msg as *mut _) {
        panic!("Call to hexapod_interfaces__msg__MotorCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MotorCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { hexapod_interfaces__msg__MotorCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { hexapod_interfaces__msg__MotorCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { hexapod_interfaces__msg__MotorCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MotorCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MotorCommand where Self: Sized {
  const TYPE_NAME: &'static str = "hexapod_interfaces/msg/MotorCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__hexapod_interfaces__msg__MotorCommand() }
  }
}


#[link(name = "hexapod_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__hexapod_interfaces__msg__MotorCommandArray() -> *const std::ffi::c_void;
}

#[link(name = "hexapod_interfaces__rosidl_generator_c")]
extern "C" {
    fn hexapod_interfaces__msg__MotorCommandArray__init(msg: *mut MotorCommandArray) -> bool;
    fn hexapod_interfaces__msg__MotorCommandArray__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MotorCommandArray>, size: usize) -> bool;
    fn hexapod_interfaces__msg__MotorCommandArray__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MotorCommandArray>);
    fn hexapod_interfaces__msg__MotorCommandArray__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MotorCommandArray>, out_seq: *mut rosidl_runtime_rs::Sequence<MotorCommandArray>) -> bool;
}

// Corresponds to hexapod_interfaces__msg__MotorCommandArray
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// A complete, atomic command for all 18 motors.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MotorCommandArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub commands: rosidl_runtime_rs::Sequence<super::super::msg::rmw::MotorCommand>,

}



impl Default for MotorCommandArray {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !hexapod_interfaces__msg__MotorCommandArray__init(&mut msg as *mut _) {
        panic!("Call to hexapod_interfaces__msg__MotorCommandArray__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MotorCommandArray {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { hexapod_interfaces__msg__MotorCommandArray__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { hexapod_interfaces__msg__MotorCommandArray__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { hexapod_interfaces__msg__MotorCommandArray__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MotorCommandArray {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MotorCommandArray where Self: Sized {
  const TYPE_NAME: &'static str = "hexapod_interfaces/msg/MotorCommandArray";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__hexapod_interfaces__msg__MotorCommandArray() }
  }
}


