/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/

#include <rmf_fleet_adapter/agv/parse_graph.hpp>

#include <rmf_traffic/geometry/Circle.hpp>
#include <rmf_utils/catch.hpp>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

namespace {
//==============================================================================
rmf_traffic::agv::VehicleTraits make_traits()
{
  return rmf_traffic::agv::VehicleTraits{
    {0.5, 0.5},
    {0.6, 1.5},
    rmf_traffic::Profile{
      rmf_traffic::geometry::make_final_convex<
        rmf_traffic::geometry::Circle>(0.5)
    }
  };
}

//==============================================================================
struct ScopedTempFile
{
  std::filesystem::path path;

  ScopedTempFile(const std::string& name, const std::string& content)
  : path(std::filesystem::temp_directory_path() / name)
  {
    std::ofstream out(path);
    out << content;
  }

  ~ScopedTempFile()
  {
    std::error_code ec;
    std::filesystem::remove(path, ec);
  }
};
} // namespace

//==============================================================================
SCENARIO("parse_graph reports clear errors for invalid graph files",
  "[parse_graph]")
{
  const auto traits = make_traits();

  WHEN("the file path does not exist")
  {
    const std::string missing_path = "/nonexistent/rmf_test_graph_257.yaml";
    THEN("it throws std::runtime_error containing the file path")
    {
      try
      {
        rmf_fleet_adapter::agv::parse_graph(missing_path, traits);
        FAIL("Expected std::runtime_error to be thrown");
      }
      catch (const std::runtime_error& e)
      {
        const std::string what = e.what();
        CHECK(what.find(missing_path) != std::string::npos);
        CHECK(what.find("Failed to open graph file") != std::string::npos);
      }
    }
  }

  WHEN("the file path uses a leading tilde")
  {
    const std::string tilde_path = "~/nonexistent/rmf_test_graph_257.yaml";
    THEN("it throws std::runtime_error containing the file path")
    {
      try
      {
        rmf_fleet_adapter::agv::parse_graph(tilde_path, traits);
        FAIL("Expected std::runtime_error to be thrown");
      }
      catch (const std::runtime_error& e)
      {
        const std::string what = e.what();
        CHECK(what.find(tilde_path) != std::string::npos);
        CHECK(what.find("Failed to open graph file") != std::string::npos);
      }
    }
  }

  WHEN("the file contains malformed YAML")
  {
    ScopedTempFile bad_yaml(
      "rmf_test_malformed_graph_257.yaml",
      "levels:\n  L1: [unclosed\n");
    THEN("it throws std::runtime_error containing the file path")
    {
      try
      {
        rmf_fleet_adapter::agv::parse_graph(bad_yaml.path.string(), traits);
        FAIL("Expected std::runtime_error to be thrown");
      }
      catch (const std::runtime_error& e)
      {
        const std::string what = e.what();
        CHECK(what.find(bad_yaml.path.string()) != std::string::npos);
        CHECK(what.find("Failed to parse graph file") != std::string::npos);
      }
    }
  }
}
