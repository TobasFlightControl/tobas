// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_cyclonedds_config/parse.hpp"

#include <cstring>
#include <format>

#include <tobas_xml_tools/core.hpp>

#include "tobas_cyclonedds_config/constants.hpp"

namespace tobas::cyclonedds
{
namespace
{
bool textToBool(const char* _text)
{
  return _text && std::strcmp(_text, "true") == 0;
}
}  // namespace

std::expected<Data, std::string> parseFromText(const std::string& _text)
{
  Data data;

  // Parse XML.
  tinyxml2::XMLDocument doc;
  if (doc.Parse(_text.c_str()) != tinyxml2::XML_SUCCESS) {
    return std::unexpected(std::format("Failed to parse XML: {}", doc.ErrorStr()));
  }

  const auto e_root = doc.RootElement();
  if (!e_root || std::strcmp(e_root->Name(), elem::kCycloneDDS) != 0) {
    return std::unexpected(std::format("The root element must be '{}'.", elem::kCycloneDDS));
  }

  const auto e_domain = e_root->FirstChildElement(elem::kDomain);
  if (e_domain) {
    data.domain_id = xml::getAttribute<int>(e_domain, attr::kDomainId);

    const auto e_general = e_domain->FirstChildElement(elem::kGeneral);
    if (e_general) {
      const auto e_ifaces = e_general->FirstChildElement(elem::kInterfaces);
      if (e_ifaces) {
        for (auto e_nic = e_ifaces->FirstChildElement(elem::kNetworkIface); e_nic;
             e_nic = e_nic->NextSiblingElement(elem::kNetworkIface)) {
          const auto name = e_nic->Attribute(attr::kNicName);
          if (!name) {
            continue;
          }
          tobas::cyclonedds::NetworkInterface nic;
          nic.name = name;
          nic.priority = xml::getAttribute<int>(e_nic, attr::kNicPriority);
          nic.multicast = xml::getAttribute<bool>(e_nic, attr::kNicMulticast);
          data.interfaces.push_back(nic);
        }
      }

      const auto e_redundant_networking = e_general->FirstChildElement(elem::kRedundantNetworking);
      if (e_redundant_networking) {
        data.redundant_networking = textToBool(e_redundant_networking->GetText());
      }
    }
  }

  return data;
}
}  // namespace tobas::cyclonedds
