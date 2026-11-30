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
/// DummyEvaluator plays the plugin that links the DRM library, loaded by a first class loader;
/// a second one, like the manager's, then creates a reference component.

#include <memory>

#include "gtest/gtest.h"
#include "pluginlib/class_loader.hpp"

#include "easynav_diagnostic_recovery/RecoveryEvaluatorBase.hpp"

using easynav_diagnostic_recovery::RecoveryEvaluatorBase;

TEST(ComponentLibraryTest, ComponentLoadsAfterAPluginThatLinksTheDrmLibrary)
{
  pluginlib::ClassLoader<RecoveryEvaluatorBase> first_loader(
    "easynav_diagnostic_recovery", "easynav_diagnostic_recovery::RecoveryEvaluatorBase");
  // Its library links easynav_diagnostic_recovery, so loading it loads the DRM library too
  std::shared_ptr<RecoveryEvaluatorBase> dummy;
  ASSERT_NO_THROW(
    dummy = first_loader.createSharedInstance("easynav_diagnostic_recovery/DummyEvaluator"));

  pluginlib::ClassLoader<RecoveryEvaluatorBase> second_loader(
    "easynav_diagnostic_recovery", "easynav_diagnostic_recovery::RecoveryEvaluatorBase");
  std::shared_ptr<RecoveryEvaluatorBase> no_path;
  EXPECT_NO_THROW(
    no_path = second_loader.createSharedInstance("easynav_diagnostic_recovery/NoPathEvaluator"));
  EXPECT_NE(no_path, nullptr);
}
