// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_cyclonedds_config/export.hpp"

#include <tobas_xml_tools/core.hpp>

#include "tobas_cyclonedds_config/constants.hpp"

namespace tobas::cyclonedds
{
namespace
{
const char* boolToText(bool _v)
{
  return _v ? "true" : "false";
}
}  // namespace

std::string exportText(const Data& _src)
{
  tinyxml2::XMLDocument doc;

  const auto e_root = doc.NewElement(elem::kCycloneDDS);
  doc.InsertEndChild(e_root);

  const auto e_domain = e_root->InsertNewChildElement(elem::kDomain);
  xml::setAttribute(e_domain, attr::kDomainId, _src.domain_id);

  {
    const auto e_general = e_domain->InsertNewChildElement(elem::kGeneral);

    {
      const auto e_ifaces = e_general->InsertNewChildElement(elem::kInterfaces);
      for (const auto& nic : _src.interfaces) {
        if (nic.name.empty()) {
          continue;
        }
        const auto e_nic = e_ifaces->InsertNewChildElement(elem::kNetworkIface);
        e_nic->SetAttribute(attr::kNicName, nic.name.c_str());
        xml::setAttribute(e_nic, attr::kNicPriority, nic.priority);
        xml::setAttribute(e_nic, attr::kNicMulticast, nic.multicast);
      }
    }

    e_general->InsertNewChildElement(elem::kRedundantNetworking)->SetText(boolToText(_src.redundant_networking));
  }

  return xml::xmlDocumentToString(&doc);
}
}  // namespace tobas::cyclonedds
