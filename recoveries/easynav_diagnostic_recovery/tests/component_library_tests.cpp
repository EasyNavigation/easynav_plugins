// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/// \file
/// \brief The reference components can be loaded after a plugin that links the DRM library.
///
/// A recovery manager of one's own (or one that inherits from the DRM) links
/// easynav_diagnostic_recovery for the base classes, and is loaded by recovery_node's class
/// loader. If the reference components lived in that library, they would be registered then,
/// under that loader, and the manager's own loader could not create them ("no factory exists").
///
/// This executable links neither library, as system_main does: pluginlib loads them.
/// For each of the three interfaces, a dummy plugin plays the plugin that links the DRM library,
/// loaded by a first class loader; a second one, like the manager's, then creates a reference
/// component.

#include <memory>
#include <string>

#include "gtest/gtest.h"
#include "pluginlib/class_loader.hpp"

#include "easynav_diagnostic_recovery/RecoveryEvaluatorBase.hpp"
#include "easynav_diagnostic_recovery/RecoveryMitigationBase.hpp"
#include "easynav_diagnostic_recovery/SafetyReflexBase.hpp"

using easynav_diagnostic_recovery::RecoveryEvaluatorBase;
using easynav_diagnostic_recovery::RecoveryMitigationBase;
using easynav_diagnostic_recovery::SafetyReflexBase;

namespace
{

/// \brief Loads \p dummy with one class loader, then \p component with another one.
template<typename BaseT>
void expect_component_loads_after_dummy(
  const std::string & base_class, const std::string & dummy, const std::string & component)
{
  pluginlib::ClassLoader<BaseT> first_loader("easynav_diagnostic_recovery", base_class);
  // Its library links easynav_diagnostic_recovery, so loading it loads the DRM library too
  std::shared_ptr<BaseT> dummy_instance;
  ASSERT_NO_THROW(dummy_instance = first_loader.createSharedInstance(dummy));

  pluginlib::ClassLoader<BaseT> second_loader("easynav_diagnostic_recovery", base_class);
  std::shared_ptr<BaseT> component_instance;
  EXPECT_NO_THROW(component_instance = second_loader.createSharedInstance(component));
  EXPECT_NE(component_instance, nullptr);
}

}  // namespace

TEST(ComponentLibraryTest, EvaluatorLoadsAfterAPluginThatLinksTheDrmLibrary)
{
  expect_component_loads_after_dummy<RecoveryEvaluatorBase>(
    "easynav_diagnostic_recovery::RecoveryEvaluatorBase",
    "easynav_diagnostic_recovery/DummyEvaluator", "easynav_diagnostic_recovery/NoPathEvaluator");
}

TEST(ComponentLibraryTest, MitigationLoadsAfterAPluginThatLinksTheDrmLibrary)
{
  expect_component_loads_after_dummy<RecoveryMitigationBase>(
    "easynav_diagnostic_recovery::RecoveryMitigationBase",
    "easynav_diagnostic_recovery/DummyMitigation", "easynav_diagnostic_recovery/RotateRecovery");
}

TEST(ComponentLibraryTest, SafetyReflexLoadsAfterAPluginThatLinksTheDrmLibrary)
{
  expect_component_loads_after_dummy<SafetyReflexBase>(
    "easynav_diagnostic_recovery::SafetyReflexBase",
    "easynav_diagnostic_recovery/DummySafetyReflex",
    "easynav_diagnostic_recovery/CollisionSafetyReflex");
}
