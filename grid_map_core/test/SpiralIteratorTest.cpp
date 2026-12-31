/*
 * SpiralIteratorTest.cpp
 *
 *  Created on: Jul 26, 2017
 *      Author: Benjamin Scholz
 *	 Institute: University of Hamburg, TAMS
 */

// Eigen
#include <Eigen/Core>

// gtest
#include <gtest/gtest.h>

// Limits
#include <cfloat>

// Vector
#include <vector>

#include "grid_map_core/iterators/SpiralIterator.hpp"
#include "grid_map_core/GridMap.hpp"


TEST(SpiralIterator, CenterOutOfMap)
{
  grid_map::GridMap map({"types"});
  map.setGeometry(grid_map::Length(8.0, 5.0), 1.0, grid_map::Position(0.0, 0.0));
  grid_map::Position center(8.0, 0.0);
  double radius = 5.0;

  grid_map::SpiralIterator iterator(map, center, radius);

  grid_map::Position iterator_position;
  map.getPosition(*iterator, iterator_position);

  EXPECT_TRUE(map.isInside(iterator_position));
}

TEST(SpiralIterator, ComparePositions)
{
  grid_map::GridMap map({"types"});
  map.setGeometry(grid_map::Length(5.0, 5.0), 1.0);
  const grid_map::Position center(0.0, 0.0);
  grid_map::SpiralIterator first(map, center, 1.5);
  grid_map::SpiralIterator second(map, center, 1.5);

  EXPECT_FALSE(first != second);
  ++first;
  ASSERT_FALSE(first.isPastEnd());
  EXPECT_TRUE(first != second);
  EXPECT_TRUE(second != first);
  ++second;
  EXPECT_FALSE(first != second);
}

TEST(SpiralIterator, ComparePastEnd)
{
  grid_map::GridMap map({"types"});
  map.setGeometry(grid_map::Length(5.0, 5.0), 1.0);
  const grid_map::Position center(0.0, 0.0);
  grid_map::SpiralIterator first(map, center, 0.0);
  grid_map::SpiralIterator second(map, center, 0.0);

  ++first;
  ASSERT_TRUE(first.isPastEnd());
  ASSERT_FALSE(second.isPastEnd());
  EXPECT_TRUE(first != second);
  EXPECT_TRUE(second != first);
  ++second;
  ASSERT_TRUE(second.isPastEnd());
  EXPECT_FALSE(first != second);
}
