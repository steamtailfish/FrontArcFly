#include <pluginlib/class_list_macros.hpp>
#include <rviz_default_plugins/displays/image/image_display.hpp>

namespace frontarc
{
class DepthImage final : public rviz_default_plugins::displays::ImageDisplay
{
protected:
  // Humble's ImageTransportDisplay disconnects again on destruction. Its
  // callback still refers to the SubscriberFilter released by onDisable().
  void onDisable() override
  {
    ImageDisplay::onDisable();
    subscription_callback_ = {};
  }

  void unsubscribe() override
  {
    ImageDisplay::unsubscribe();
    subscription_callback_ = {};
  }
};
}  // namespace frontarc

PLUGINLIB_EXPORT_CLASS(frontarc::DepthImage, rviz_common::Display)
