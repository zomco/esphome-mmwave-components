#pragma once
#ifndef MWCP_HOST_MWCP_RADAR_H
#define MWCP_HOST_MWCP_RADAR_H

#include "mwcp_service.h"

namespace esphome {
namespace mmwave_host {

/// Model adapter. Session, codec, jobs and storage stay in the host.
/// A model reports one legal frame through mwcp_set_observer; it does not
/// invent a second protocol.
class MwcpRadar {
 public:
  virtual ~MwcpRadar() = default;
  virtual const char *mwcp_configured_model() const = 0;
  virtual const char *mwcp_dimension() const = 0;
  virtual int mwcp_max_targets() const = 0;
  virtual uint32_t mwcp_features() const = 0;
  virtual void mwcp_set_observer(mwcp_host::MwcpObserver fn, void *user) = 0;
  virtual bool mwcp_is_r60() const { return false; }
  virtual void mwcp_set_applying(bool) {}
  virtual void mwcp_apply_install(float, float, float, float, float, float) {}
  virtual void mwcp_clear_boundary() {}
  virtual void mwcp_add_boundary_point(float, float) {}
  virtual void mwcp_clear_area(uint8_t) {}
  virtual void mwcp_add_area_point(uint8_t, float, float) {}
  virtual bool mwcp_export_legacy(mwcp_host::LegacyInstall *) { return false; }
  /// 0 after the model accepted a reset command. -1 when this model has no reset.
  virtual int mwcp_reset_module() { return -1; }
};

}  // namespace mmwave_host
}  // namespace esphome
#endif
