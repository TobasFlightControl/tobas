// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

namespace tobas::cyclonedds
{
namespace elem
{
static constexpr char kCycloneDDS[] = "CycloneDDS";
static constexpr char kDomain[] = "Domain";
static constexpr char kGeneral[] = "General";
static constexpr char kInterfaces[] = "Interfaces";
static constexpr char kNetworkIface[] = "NetworkInterface";
static constexpr char kRedundantNetworking[] = "RedundantNetworking";
}  // namespace elem

namespace attr
{
static constexpr char kDomainId[] = "Id";
static constexpr char kNicName[] = "name";
static constexpr char kNicPriority[] = "priority";
static constexpr char kNicMulticast[] = "multicast";
}  // namespace attr
}  // namespace tobas::cyclonedds
