#pragma once

#include "rclcpp/rclcpp.hpp"
#include "uamc_interfaces/msg/authorized_drive_v2.hpp"
#include "uamc_interfaces/msg/backend_status.hpp"

#include "physical_adapter_core.hpp"

namespace uamc::physical_adapter
{

/// The one mapping from the authority's drive message to the adapter core's input, used by both
/// `physical_adapter` and `vehicle_link`.
AuthorizedDriveInput to_adapter_input(const uamc_interfaces::msg::AuthorizedDriveV2 & message);

/// The one mapping from the adapter core's status to the /physical/backend message, stamped
/// `stamp`; used by both nodes.
uamc_interfaces::msg::BackendStatus to_backend_status(
  const AdapterBackendStatus & status, const rclcpp::Time & stamp);

}  // namespace uamc::physical_adapter
