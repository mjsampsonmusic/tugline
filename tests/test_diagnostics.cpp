#include <gtest/gtest.h>

#include <set>

#include "tugline/diagnostics.h"

using namespace tug;

TEST(Diagnostics, RaiseClearAndCount) {
  Diagnostics d;
  EXPECT_TRUE(d.raise(fault::kScanStale, 1.0));
  EXPECT_FALSE(d.raise(fault::kScanStale, 1.1));  // already active
  EXPECT_TRUE(d.active(fault::kScanStale));
  EXPECT_TRUE(d.clear(fault::kScanStale, 2.0));
  EXPECT_FALSE(d.clear(fault::kScanStale, 2.1));
  EXPECT_TRUE(d.raise(fault::kScanStale, 3.0));
  const FaultRecord& r = d.records().at(fault::kScanStale);
  EXPECT_EQ(r.count, 2);
  EXPECT_DOUBLE_EQ(r.first_seen, 1.0);
  EXPECT_DOUBLE_EQ(r.last_change, 3.0);
}

TEST(Diagnostics, OneFramePerChange) {
  Diagnostics d;
  d.raise(fault::kOverspeed, 1.0);
  d.raise(fault::kOverspeed, 1.1);
  d.clear(fault::kOverspeed, 2.0);
  const auto frames = d.takeChanges();
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_TRUE(frames[0].active);
  EXPECT_EQ(frames[0].severity, static_cast<uint8_t>(Severity::Critical));
  EXPECT_FALSE(frames[1].active);
  EXPECT_TRUE(d.takeChanges().empty());
}

TEST(Diagnostics, SeverityQueries) {
  Diagnostics d;
  d.raise(fault::kImuLost, 0.0);
  EXPECT_TRUE(d.anyActive(Severity::Warning));
  EXPECT_FALSE(d.anyActive(Severity::Critical));
  d.raise(fault::kDriveTracking, 0.0);
  EXPECT_TRUE(d.anyActive(Severity::Critical));
  EXPECT_EQ(d.activeCodes().size(), 2u);
}

TEST(Diagnostics, FaultTableIsConsistent) {
  std::set<uint16_t> codes;
  std::set<std::string> names;
  for (const FaultInfo& f : faultTable()) {
    EXPECT_TRUE(codes.insert(f.code).second) << "duplicate code " << f.code;
    EXPECT_TRUE(names.insert(f.name).second) << "duplicate name " << f.name;
    EXPECT_EQ(faultCodeByName(f.name), f.code);
    EXPECT_EQ(faultName(f.code), f.name);
  }
  EXPECT_EQ(faultName(0xBEEF), "0xBEEF");
  EXPECT_FALSE(faultCodeByName("NOT_A_FAULT"));
}
