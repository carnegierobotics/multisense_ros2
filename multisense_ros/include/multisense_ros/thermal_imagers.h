/**
 * @file thermal_imagers.h
 *
 * Copyright 2026
 * Carnegie Robotics, LLC
 * 4501 Hatfield Street, Pittsburgh, PA 15201
 * http://www.carnegierobotics.com
 *
 * All rights reserved.
 **/

#pragma once

#include <cstddef>
#include <cstdint>

#include <MultiSense/MultiSenseTypes.hh>
#include <MultiSense/wire/ThermalMessage.hh>

namespace multisense_ros
{

constexpr std::size_t thermal_imager_count(
    multisense::MultiSenseInfo::DeviceInfo::HardwareRevision hardware_revision)
{
    using HardwareRevision = multisense::MultiSenseInfo::DeviceInfo::HardwareRevision;
    namespace wire = crl::multisense::details::wire;

    switch (hardware_revision)
    {
        case HardwareRevision::STT6:
            return wire::THERMAL_STT6_IMAGER_COUNT;
        case HardwareRevision::STT8:
            return wire::THERMAL_STT8_IMAGER_COUNT;
        default:
            return 0;
    }
}

constexpr bool thermal_imager_enabled(
    multisense::MultiSenseInfo::DeviceInfo::HardwareRevision hardware_revision,
    uint32_t enable_mask,
    std::size_t imager_id)
{
    if (imager_id >= thermal_imager_count(hardware_revision))
    {
        return false;
    }

    constexpr std::size_t bits_per_bank = 4;
    using HardwareRevision = multisense::MultiSenseInfo::DeviceInfo::HardwareRevision;

    if (hardware_revision == HardwareRevision::STT8)
    {
        // Each T8 imager has its own bank. The low two bits carry the enable flags.
        return ((enable_mask >> (imager_id * bits_per_bank)) & 0x3u) != 0;
    }

    // Each T6 bank has two imagers, with one enable bit for each.
    constexpr std::size_t imagers_per_bank = 2;
    const auto bank = imager_id / imagers_per_bank;
    const auto bank_imager = imager_id % imagers_per_bank;
    return (enable_mask & (1u << (bank * bits_per_bank + bank_imager))) != 0;
}

} // namespace multisense_ros
