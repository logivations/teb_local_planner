// acc_lim_x while the robot carries a load (loaded_topic, loaded_acc_lim_x): TebConfig::updateAccLimX
#include <gtest/gtest.h>

#include "teb_local_planner/teb_config.h"

using teb_local_planner::TebConfig;

TEST(LoadedAccLimit, lowered_only_while_loaded)
{
  TebConfig cfg;
  cfg.robot.base_acc_lim_x = 1.0;
  cfg.robot.loaded_acc_lim_x = 0.6;
  cfg.updateAccLimX();
  EXPECT_DOUBLE_EQ(cfg.robot.acc_lim_x, 1.0);
  cfg.robot.loaded = true;
  cfg.updateAccLimX();
  EXPECT_DOUBLE_EQ(cfg.robot.acc_lim_x, 0.6);
  cfg.robot.loaded = false;
  cfg.updateAccLimX();
  EXPECT_DOUBLE_EQ(cfg.robot.acc_lim_x, 1.0);
}

TEST(LoadedAccLimit, off_or_above_the_configured_limit_keeps_it)
{
  TebConfig cfg;
  cfg.robot.base_acc_lim_x = 0.4;
  cfg.robot.loaded = true;
  cfg.robot.loaded_acc_lim_x = 0.0;  // off
  cfg.updateAccLimX();
  EXPECT_DOUBLE_EQ(cfg.robot.acc_lim_x, 0.4);
  cfg.robot.loaded_acc_lim_x = 0.6;  // never raises acc_lim_x
  cfg.updateAccLimX();
  EXPECT_DOUBLE_EQ(cfg.robot.acc_lim_x, 0.4);
}
