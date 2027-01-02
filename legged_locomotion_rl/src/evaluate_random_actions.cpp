// Copyright (c) 2026, Bartłomiej Krajewski
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.

// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.

// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.

/*
 * Authors: Bartłomiej Krajewski (https://github.com/BartlomiejK2)
 */

/**
 * Runs the environment with random actions (as at the start of training) without a learned policy: shows which
 * actions make the robot fall and checks the MPC, the WBC and the simulator in many short episodes.
 * Usage: evaluate_random_actions [environment number] [episodes of every environment] [action groups] [seed]
 *   [decisions between phase changes] [action filter factor] [MPC config directory] [robustness] [scene]
 *   [simulator config file] [end effector history] [WBC config file]
 *  - environments run in parallel threads,
 *  - action groups: comma separated gait (stepping frequency, swing ratio), phases, gaits (phase offsets of a random
 *    gait of Meldog: trot, pace, bound or walk), swing, wrench, or none or all (without gaits).
 *    Other actions are constant: trot with swing parameters from the middle of ranges, no virtual wrench,
 *  - episodes of a seed: random numbers of an episode (start place, robot, commands, pushes, noise, random actions)
 *    depend only on the seed and the index of the episode, so programs with the same seed and the same number of
 *    all episodes compare settings in the same episodes (scripts/compare_evaluations.py),
 *  - random phase offsets change every given number of decisions (default 1: every decision), other random
 *    actions in every decision,
 *  - action filter factor of the environment settings is replaced by the given one,
 *  - MPC config directory with task.info, legged_model.info and meldog.urdf (default: config of the robot),
 *    e.g. a copy with another maximum phase offset rate,
 *  - robustness: on (default, settings of the configs) or off: nominal simulator model, no pushes, constant
 *    velocity command of an episode and no observation noise (as before these features),
 *  - scene: MJCF file of the MuJoCo scene (default: the training scene, e.g. config/mujoco/flat_stairs.xml),
 *  - simulator config file (default: config/mujoco_simulator.info), e.g. a copy with other terrain thresholds,
 *  - end effector history: duration [s] of the end effector states printed before every fall (every 0.01 s,
 *    default 0: none), see EndEffectorHistory,
 *  - WBC config file (default: legged_wbc.info of the robot), e.g. a copy without the search for the ground.
 * Prints:
 *  - every episode in one CSV line (EPISODE, names of the columns in the first one), with the probable cause of
 *    a fall and all events before it (see FallAnalysis): "cause@time from the start of the fall [s] end effector
 *    value" separated by ";",
 *  - the last decisions of every episode that ended before the time limit (FALL),
 *  - a summary (RESULT) with planned touchdowns of all episodes by where the end effector was relative to the region
 *    of its planned foothold and how many of them were late (RESULT touchdowns, see TouchdownStatistics), falls by
 *    their probable cause and how frequent events of the causes are before falls and without them (RESULT falls),
 *  - falls of every leg layout (LAYOUT: end effectors with the same phase offset) and change of the leg layout
 *    (CHANGE).
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <terrain_model/core/TerrainModel.hpp>
#include <terrain_model/core/TerrainPlane.hpp>
#include <terrain_model/core/Types.hpp>

#include <legged_locomotion_rl/core/FallAnalysis.hpp>
#include <legged_locomotion_rl/core/LeggedEnvironment.hpp>
#include <legged_locomotion_rl/core/LeggedEnvironmentSettings.hpp>
#include <legged_locomotion_rl/core/TouchdownStatistics.hpp>
#include <legged_locomotion_rl/core/TrainingLog.hpp>
#include <legged_locomotion_rl/mujoco/MujocoScene.hpp>
#include <legged_locomotion_rl/mujoco/MujocoSimulator.hpp>
#include <legged_locomotion_rl/mujoco/MujocoSimulatorSettings.hpp>

using namespace legged_locomotion_rl;
namespace definitions = legged_locomotion_rl::Definitions;

namespace
{
  // Longest episode, 10 s for the decision period 0.1 s
  constexpr size_t maximumEpisodeLength = 100;

  // Fall in this number of decisions after a change of the leg layout is a fall of the change (1 s)
  constexpr size_t changeFallDecisions = 10;

  // Touchdown without measured contact this long after the planned one is late [s] (long search for the ground)
  constexpr double lateTouchdownDuration = 0.1;

  // Planned foothold closer than this to the edge of its region is at the edge [m]
  constexpr double footholdEdgeMargin = 0.01;

  // Missed contact of an end effector higher than this above the terrain at the planned touchdown: hanging leg [m]
  constexpr double hangingLegHeight = 0.05;

  FallAnalysis::Settings getFallAnalysisSettings()
  {
    FallAnalysis::Settings settings;
    settings.window = 1.0;
    settings.fallTilt = 20.0 * M_PI / 180.0;
    settings.fallDrop = 0.1;
    settings.missingContactDuration = lateTouchdownDuration;
    settings.earlyContactDuration = 0.05;
    settings.footholdEdgeMargin = footholdEdgeMargin;
    return settings;
  }

  struct Counter
  {
    size_t number = 0;
    size_t falls = 0;
  };

  struct Results
  {
    size_t episodes = 0;
    size_t decisions = 0;
    size_t mpcDivergences = 0;
    double reward = 0.0;

    // Number of episodes with every start place and termination reason
    std::map<std::string, size_t> terminations;

    // Decisions and falls in every leg layout, changes of the leg layout and falls after them
    std::map<std::string, Counter> layouts;
    std::map<std::string, Counter> changes;
    size_t fallsAfterChange = 0;
    size_t falls = 0;

    // Planned touchdowns of every category
    TouchdownStatistics::Counters touchdowns{};

    // Probable causes of falls, falls of every cause chosen for a hanging leg, falls by their start
    FallAnalysis::Counters fallCauses;
    std::array<size_t, FallAnalysis::CAUSE_NUMBER> hangingLegFalls{};
    std::map<std::string, size_t> fallStarts;

    void add(const Results& other)
    {
      fallCauses.add(other.fallCauses);
      for(size_t i = 0; i < hangingLegFalls.size(); ++i) hangingLegFalls[i] += other.hangingLegFalls[i];
      for(const auto& [name, number]: other.fallStarts) fallStarts[name] += number;
      TouchdownStatistics::add(touchdowns, other.touchdowns);
      episodes += other.episodes;
      decisions += other.decisions;
      mpcDivergences += other.mpcDivergences;
      reward += other.reward;
      fallsAfterChange += other.fallsAfterChange;
      falls += other.falls;
      for(const auto& [reason, number]: other.terminations) terminations[reason] += number;
      for(const auto& [name, counter]: other.layouts)
      {
        layouts[name].number += counter.number;
        layouts[name].falls += counter.falls;
      }
      for(const auto& [name, counter]: other.changes)
      {
        changes[name].number += counter.number;
        changes[name].falls += counter.falls;
      }
    }
  };

  // End effectors grouped by their phase offset (relative to end effector 0, in [0, 1)), e.g. trot of Meldog:
  // "0: RFF_link LRF_link | 0.5: RRF_link LFF_link"
  std::string getLegLayout(const std::vector<double>& phaseOffsets, const std::vector<std::string>& endEffectorNames)
  {
    std::map<long, std::string> groups;
    for(size_t i = 0; i < endEffectorNames.size(); ++i)
    {
      const double offset = i == 0 ? 0.0 : phaseOffsets[i - 1];
      const long key = std::lround(1000.0 * (offset - std::floor(offset))) % 1000;
      groups[key] += (groups[key].empty() ? "" : " ") + endEffectorNames[i];
    }
    std::ostringstream layout;
    for(const auto& [key, names]: groups)
    {
      layout << (layout.tellp() > 0 ? " | " : "") << static_cast<double>(key) / 1000.0 << ": " << names;
    }
    return layout.str();
  }

  // Phase offsets of end effectors 1, 2, 3 relative to end effector 0 of Meldog gaits (end effector names in the
  // order of the controller), in [-0.5, 0.5] as in the action
  std::vector<std::vector<double>> getMeldogGaits(const std::vector<std::string>& endEffectorNames)
  {
    const std::vector<std::string> meldogNames = {"RFF_link", "RRF_link", "LFF_link", "LRF_link"};
    if(endEffectorNames != meldogNames)
    {
      throw std::invalid_argument("Gaits are defined for end effectors of Meldog (RFF_link, RRF_link, LFF_link, "
        "LRF_link)!");
    }
    return {
      {0.5, 0.5, 0.0},    // trot: diagonal legs together
      {0.0, 0.5, 0.5},    // pace: legs of one side together
      {0.5, 0.0, 0.5},    // bound: front legs together, rear legs together
      {-0.25, 0.5, 0.25}  // walk: one leg at a time (right front, left rear, right rear, left front)
    };
  }

  // Elements of the action that are random phase offsets
  bool isPhaseOffset(size_t element)
  {
    return element >= definitions::PHASE_OFFSETS_INDEX &&
      element < definitions::PHASE_OFFSETS_INDEX + definitions::PHASE_OFFSETS_DIM;
  }

  // Elements of the action that are random
  std::vector<size_t> getRandomElements(const std::string& groups)
  {
    std::vector<size_t> elements;
    const auto add = [&](const std::string& name, size_t start, size_t size)
    {
      if(groups != "all" && ("," + groups + ",").find("," + name + ",") == std::string::npos) return;
      for(size_t i = start; i < start + size; ++i) elements.push_back(i);
    };
    add("gait", definitions::STEPPING_FREQUENCY_INDEX, 2);
    add("phases", definitions::PHASE_OFFSETS_INDEX, definitions::PHASE_OFFSETS_DIM);
    add("swing", definitions::SWING_PARAMETERS_INDEX,
      definitions::SWING_PARAMETER_DIM * definitions::END_EFFECTOR_NUMBER);
    add("wrench", definitions::WRENCH_INDEX, definitions::WRENCH_DIM);
    return elements;
  }

  // Geoms of the end effectors in the end effector order of the simulator
  std::vector<int> getEndEffectorGeoms(const MujocoSimulator& simulator)
  {
    std::vector<int> geoms;
    for(const auto& name: simulator.getEndEffectorNames())
    {
      geoms.push_back(mj_name2id(&simulator.getModel(), mjOBJ_GEOM, name.c_str()));
    }
    return geoms;
  }

  // Centers of the end effector geoms (the end effector frames of the MPC when the geoms are centered on them,
  // e.g. foot spheres of Meldog), world frame
  std::vector<Eigen::Vector3d> getEndEffectorPositions(const MujocoSimulator& simulator,
    const std::vector<int>& geoms)
  {
    std::vector<Eigen::Vector3d> positions;
    for(const int geom: geoms)
    {
      const mjtNum* center = simulator.getData().geom_xpos + 3 * geom;
      positions.emplace_back(center[0], center[1], center[2]);
    }
    return positions;
  }

  // Height of the lowest point of the end effector geom (of its bounding sphere if it is not a sphere) above the
  // terrain of the scene [m]
  double getClearance(const MujocoSimulator& simulator, int geom, const Eigen::Vector3d& center)
  {
    const mjModel& model = simulator.getModel();
    const double radius = model.geom_type[geom] == mjGEOM_SPHERE ? model.geom_size[3 * geom] : model.geom_rbound[geom];
    return center.z() - radius - simulator.getScene().getTerrainHeight(center.x(), center.y());
  }

  const MujocoSimulator& getMujocoSimulator(const LeggedEnvironment& environment)
  {
    const auto* simulator = dynamic_cast<const MujocoSimulator*>(&environment.getSimulator());
    if(simulator == nullptr)
    {
      throw std::invalid_argument("Evaluation needs the MuJoCo simulator!");
    }
    return *simulator;
  }

  // Distance [m] or "-" when it is not known
  std::string formatDistance(double distance)
  {
    if(!std::isfinite(distance)) return "-";
    std::ostringstream text;
    text << std::fixed << std::setprecision(3) << distance;
    return text.str();
  }

  /**
   * States of the end effectors at the control rate (sampled every 0.01 s) for the last duration of an episode,
   * one line per sample: base height above the terrain of the scene [m], number of actuators at their torque
   * limits, then for every end effector:
   *  - contact flags planned by the MPC, used by the WBC and measured (1: contact), then 1 when the end effector
   *    searches for the ground (planned contact without measured contact),
   *  - normal forces planned by the MPC (vertical, point contacts only) and measured [N],
   *  - clearance: height of the lowest point of the end effector geom (of its bounding sphere if it is not
   *    a sphere) above the terrain of the scene [m],
   *  - terrain error: height of the MPC terrain plane under the end effector minus the height of the scene [m],
   *  - time to the planned touchdown [s] ("-": in contact),
   *  - planned foothold (of the next touchdown in swing, of the stance in contact, LocomotionController, "fh -":
   *    none): horizontal distance of the end effector (geom center) to it [m], distances of the planned foothold
   *    (r), of the end effector planned by the MPC (m) and of the end effector (a) to the edge of the region of the
   *    foothold along the terrain plane [m] (positive inside, "-": region not known).
   */
  class EndEffectorHistory
  {
    public:
      EndEffectorHistory(const LeggedEnvironment& environment, double duration):
        environment_(environment), duration_(duration), simulator_(&getMujocoSimulator(environment)),
        geoms_(getEndEffectorGeoms(*simulator_))
      {
        const mjModel& model = simulator_->getModel();
        for(const auto& name: simulator_->getJointNames())
        {
          joints_.push_back(mj_name2id(&model, mjOBJ_JOINT, name.c_str()));
        }
      }

      // New episode
      void clear()
      {
        lines_.clear();
        nextTime_ = -std::numeric_limits<double>::infinity();
      }

      // Called after every control step
      void record()
      {
        const auto& state = simulator_->getState();
        if(state.time < nextTime_ - 1e-9) return;
        nextTime_ = state.time + samplePeriod;

        const auto& controller = environment_.getController();
        const mjModel& model = simulator_->getModel();
        const MujocoScene& scene = simulator_->getScene();

        // Actuators at their limits (scaled by the motor strengths)
        const auto& actuatorTorques = simulator_->getAppliedActuatorTorques();
        const auto& strengths = simulator_->getMotorStrengths();
        size_t saturated = 0;
        for(size_t i = 0; i < joints_.size(); ++i)
        {
          const double lower = strengths[i] * model.jnt_actfrcrange[2 * joints_[i]];
          const double upper = strengths[i] * model.jnt_actfrcrange[2 * joints_[i] + 1];
          if(actuatorTorques(i) <= lower + 1e-6 || actuatorTorques(i) >= upper - 1e-6) ++saturated;
        }

        const auto& plannedFlags = controller.getPlannedContactFlags();
        const auto& wbcFlags = controller.getContactFlags();
        const auto& searchFlags = controller.getContactSearchFlags();
        const auto& timesToTouchdown = controller.getTimesToTouchdown();
        const auto& desiredInput = controller.getDesiredInput();
        const auto& normalForces = simulator_->getEndEffectorNormalForces();
        const auto& footholds = controller.getPlannedFootholds();
        const auto& plannedPositions = controller.getDesiredEndEffectorPositions();
        const auto positions = getEndEffectorPositions(*simulator_, geoms_);
        const bool pointContacts = static_cast<size_t>(desiredInput.size()) ==
          3 * geoms_.size() + joints_.size();

        std::ostringstream line;
        line << std::fixed << std::setprecision(3) << "    " << state.time << " s: h "
          << state.basePosition.z() - scene.getTerrainHeight(state.basePosition.x(), state.basePosition.y())
          << " saturated " << saturated;
        for(size_t i = 0; i < geoms_.size(); ++i)
        {
          const Eigen::Vector3d& center = positions[i];
          const double sceneHeight = scene.getTerrainHeight(center.x(), center.y());

          // Height of the MPC terrain plane at the end effector
          const auto plane = simulator_->getTerrain().getLocalTerrainAtPositionInWorldAlongGravity(center);
          const terrain_model::vector3_t normal = plane.getSurfaceNormalInWorld();
          const terrain_model::vector3_t& point = plane.getPosition();
          const double planeHeight = point.z() - (normal.x() * (center.x() - point.x())
            + normal.y() * (center.y() - point.y())) / normal.z();

          line << " | " << simulator_->getEndEffectorNames()[i] << " " << plannedFlags[i] << wbcFlags[i]
            << state.contacts[i] << searchFlags[i] << " F " << std::setprecision(0)
            << (pointContacts ? desiredInput(3 * i + 2) : std::numeric_limits<double>::quiet_NaN()) << "/"
            << normalForces[i] << std::setprecision(3) << " c "
            << getClearance(*simulator_, geoms_[i], center) << " e "
            << planeHeight - sceneHeight << " td ";
          if(std::isfinite(timesToTouchdown[i]))
          {
            line << timesToTouchdown[i];
          }
          else
          {
            line << "-";
          }

          const auto& foothold = footholds[i];
          if(foothold.valid)
          {
            line << " fh " << (positions[i] - foothold.position).head<2>().norm()
              << " r " << formatDistance(foothold.getEdgeDistance(foothold.position))
              << " m " << formatDistance(foothold.getEdgeDistance(plannedPositions[i]))
              << " a " << formatDistance(foothold.getEdgeDistance(positions[i]));
          }
          else
          {
            line << " fh -";
          }
        }

        lines_.emplace_back(state.time, line.str());
        while(!lines_.empty() && lines_.front().first < state.time - duration_) lines_.pop_front();
      }

      void print(std::ostream& stream) const
      {
        for(const auto& [time, line]: lines_) stream << line << "\n";
      }

    private:
      static constexpr double samplePeriod = 0.01;

      const LeggedEnvironment& environment_;
      const double duration_;
      const MujocoSimulator* const simulator_;
      const std::vector<int> geoms_;
      std::vector<int> joints_;
      std::deque<std::pair<double, std::string>> lines_;
      double nextTime_ = -std::numeric_limits<double>::infinity();
  };

  // State of the base for the fall analysis, height above the mean terrain height of the scene under end effectors
  FallAnalysis::BaseState getBaseState(const LeggedEnvironment& environment, const MujocoSimulator& simulator,
    const std::vector<Eigen::Vector3d>& endEffectorPositions)
  {
    const auto& state = simulator.getState();
    double terrainHeight = 0.0;
    for(const auto& position: endEffectorPositions)
    {
      terrainHeight += simulator.getScene().getTerrainHeight(position.x(), position.y())
        / static_cast<double>(endEffectorPositions.size());
    }
    FallAnalysis::BaseState base;
    base.time = state.time;
    base.height = state.basePosition.z() - terrainHeight;
    base.tilt = std::acos(std::clamp((state.baseOrientation * Eigen::Vector3d::UnitZ()).z(), -1.0, 1.0));
    base.pushForce = environment.getPushForce().norm();
    base.mpcDiverged = environment.getConsecutiveMpcDivergences() > 0;
    return base;
  }

  std::vector<FallAnalysis::EndEffectorState> getEndEffectorStates(const LeggedEnvironment& environment,
    const MujocoSimulator& simulator, const std::vector<int>& geoms, const std::vector<Eigen::Vector3d>& positions)
  {
    const auto& controller = environment.getController();
    std::vector<FallAnalysis::EndEffectorState> states(geoms.size());
    for(size_t i = 0; i < geoms.size(); ++i)
    {
      auto& state = states[i];
      state.plannedContact = controller.getPlannedContactFlags()[i];
      state.measuredContact = simulator.getState().contacts[i];
      state.timeToTouchdown = controller.getTimesToTouchdown()[i];
      state.clearance = getClearance(simulator, geoms[i], positions[i]);
      state.plannedPosition = controller.getDesiredEndEffectorPositions()[i];
      state.position = positions[i];
    }
    return states;
  }

  // Names of the columns of EPISODE lines
  const std::string episodeColumns = "seed,episode,start_place,decisions,reward,mpc_divergences,terminated,"
    "termination_reason,fall_start,fall_start_time,cause,events";

  // CSV line of an ended episode
  std::string getEpisodeLine(unsigned seed, size_t episodeIndex, const LeggedEnvironment::EpisodeStatistics& episode,
    const FallAnalysis::Report& report, const std::vector<std::string>& endEffectorNames)
  {
    std::ostringstream events;
    events << std::setprecision(3);
    for(const auto& event: report.events)
    {
      events << (events.tellp() > 0 ? ";" : "") << FallAnalysis::getCauseNames()[event.cause] << "@"
        << event.start - report.fallStartTime << " " << (event.endEffector < 0 ? "robot" :
        endEffectorNames[static_cast<size_t>(event.endEffector)]) << " " << event.value;
    }
    std::ostringstream line;
    line << "EPISODE " << seed << "," << episodeIndex << "," << TrainingLog::toCsvField(episode.startPlace) << ","
      << episode.decisions << "," << episode.reward << "," << episode.mpcDivergences << "," << episode.terminated;
    if(episode.terminated)
    {
      // Reasons can have line breaks (messages of solvers), an episode is one line of the log
      std::string reason = episode.terminationReason;
      std::replace(reason.begin(), reason.end(), '\n', ' ');
      line << "," << TrainingLog::toCsvField(reason) << "," << FallAnalysis::getFallStartName(report.fallStart) << ","
        << report.fallStartTime << "," << TrainingLog::toCsvField(FallAnalysis::getCauseNames()[report.cause]) << ","
        << TrainingLog::toCsvField(events.str());
    }
    else
    {
      line << ",,,,,";
    }
    line << "\n";
    return line.str();
  }

  // Nominal simulator model, no pushes, one velocity command per episode, no observation noise
  void disableRobustness(LeggedEnvironmentSettings& settings, MujocoSimulatorSettings& simulatorSettings)
  {
    auto& randomization = simulatorSettings.randomization;
    randomization = MujocoSimulatorSettings::Randomization();

    settings.minimumCommandDuration = settings.maximumCommandDuration = 1.0e6;
    settings.zeroCommandProbability = 0.0;
    settings.minimumShortPushForce = settings.maximumShortPushForce = 0.0;
    settings.minimumLongPushForce = settings.maximumLongPushForce = 0.0;
    settings.linearVelocityObservationNoise = 0.0;
    settings.angularVelocityObservationNoise = 0.0;
    settings.gravityObservationNoise = 0.0;
    settings.baseHeightObservationNoise = 0.0;
    settings.jointPositionObservationNoise = 0.0;
    settings.jointVelocityObservationNoise = 0.0;
    settings.terrainHeightObservationNoise = 0.0;
  }

  Results runEpisodes(LeggedEnvironment& environment, size_t episodes, const std::vector<size_t>& randomElements,
    bool randomGaits, size_t phaseChangeDecisions, unsigned seed, size_t firstEpisodeIndex,
    double endEffectorHistoryDuration)
  {
    std::unique_ptr<EndEffectorHistory> endEffectorHistory;
    if(endEffectorHistoryDuration > 0.0)
    {
      endEffectorHistory = std::make_unique<EndEffectorHistory>(environment, endEffectorHistoryDuration);
    }

    // Planned touchdowns of all episodes and causes of falls
    const auto& simulator = getMujocoSimulator(environment);
    const auto endEffectorGeoms = getEndEffectorGeoms(simulator);
    TouchdownStatistics touchdownStatistics(environment.getController().getEndEffectorNumber(),
      lateTouchdownDuration, footholdEdgeMargin);
    FallAnalysis fallAnalysis(environment.getController().getEndEffectorNumber(), getFallAnalysisSettings());
    environment.setControlStepCallback([&]()
    {
      const auto& controller = environment.getController();
      const auto& state = simulator.getState();
      const auto positions = getEndEffectorPositions(simulator, endEffectorGeoms);

      // Not finite state ends the episode, there is no terrain under it
      const bool finite = state.basePosition.allFinite() && std::all_of(positions.begin(), positions.end(),
        [](const Eigen::Vector3d& position) {return position.allFinite();});
      if(!finite) return;

      touchdownStatistics.update(state.time, controller.getPlannedContactFlags(), state.contacts,
        controller.getPlannedFootholds(), controller.getDesiredEndEffectorPositions(), positions);
      fallAnalysis.update(getBaseState(environment, simulator, positions),
        getEndEffectorStates(environment, simulator, endEffectorGeoms, positions), controller.getPlannedFootholds());
      if(endEffectorHistory)
      {
        endEffectorHistory->record();
      }
    });

    const auto& endEffectorNames = environment.getController().getEndEffectorNames();
    const auto gaits = randomGaits ? getMeldogGaits(endEffectorNames) : std::vector<std::vector<double>>();

    std::mt19937 generator;
    const auto uniform = [&generator](double minimum, double maximum)
    {
      return std::uniform_real_distribution<double>(0.0, 1.0)(generator) * (maximum - minimum) + minimum;
    };

    Results results;
    for(size_t episode = 0; episode < episodes; ++episode)
    {
      // Own random numbers of every episode, other episodes and their lengths do not change them
      const size_t episodeIndex = firstEpisodeIndex + episode;
      std::seed_seq episodeSeed{seed, static_cast<unsigned>(episodeIndex)};
      generator.seed(episodeSeed);

      environment.reset(uniform);
      touchdownStatistics.clear();
      fallAnalysis.clear();
      if(endEffectorHistory)
      {
        endEffectorHistory->clear();
      }

      // Trot of Meldog: diagonal pairs of end effectors are (0, 3) and (1, 2)
      LeggedEnvironment::Action action;
      action.fill(0.0);
      action[definitions::STEPPING_FREQUENCY_INDEX] = -0.5;
      action[definitions::PHASE_OFFSETS_INDEX] = -1.0;
      action[definitions::PHASE_OFFSETS_INDEX + 1] = -1.0;

      size_t length = 0;
      std::string layout;
      std::string lastChange;
      size_t lastChangeDecision = 0;
      std::ostringstream history;
      history << std::fixed << std::setprecision(2);
      while(length < maximumEpisodeLength && !environment.isTerminated())
      {
        for(const size_t element: randomElements)
        {
          if(!isPhaseOffset(element) || length % phaseChangeDecisions == 0) action[element] = uniform(-1.0, 1.0);
        }
        if(randomGaits && length % phaseChangeDecisions == 0)
        {
          const auto& gait = gaits[std::min(gaits.size() - 1, static_cast<size_t>(uniform(0.0, 4.0)))];
          for(size_t i = 0; i < gait.size(); ++i) action[definitions::PHASE_OFFSETS_INDEX + i] = 2.0 * gait[i];
        }
        environment.step(action, uniform);

        // Leg layout of the decision (gait of the controller), changes after the first decision
        const std::string newLayout = getLegLayout(environment.getController().getGaitParameters().phaseOffsets,
          endEffectorNames);
        if(length > 0 && newLayout != layout)
        {
          lastChange = layout + "  ->  " + newLayout;
          lastChangeDecision = length;
          ++results.changes[lastChange].number;
        }
        layout = newLayout;
        ++results.layouts[layout].number;
        ++length;
        results.mpcDivergences += environment.getMpcDivergences();
        results.reward += environment.getReward();

        // Position, tilt [deg] and velocity (heading, lateral, yaw rate) of the base, largest joint torque of the
        // WBC [Nm] (joint space: with transmissions it can be above the actuator limits), MPC divergences
        const auto& state = environment.getSimulator().getState();
        const double baseAxisZ = (state.baseOrientation * Eigen::Vector3d::UnitZ()).z();
        const double tilt = std::acos(std::clamp(baseAxisZ, -1.0, 1.0));
        LeggedEnvironment::Observation observation;
        environment.observe(observation);
        double maximumTorque = 0.0;
        for(size_t i = 0; i < definitions::JOINT_NUMBER; ++i)
        {
          maximumTorque = std::max(maximumTorque, std::abs(observation[definitions::JOINT_TORQUES_INDEX + i]
            * environment.getSettings().jointTorqueScale));
        }
        history << "  " << state.time << " s: x " << state.basePosition.x() << " y "
          << state.basePosition.y() << " z " << state.basePosition.z() << " tilt " << tilt * 180.0 / M_PI
          << " joint torque " << maximumTorque
          << " v " << state.baseLinearVelocity.x() << " " << state.baseLinearVelocity.y() << " "
          << state.baseAngularVelocity.z() << " command " << environment.getCommand()[0] << " "
          << environment.getCommand()[1] << " " << environment.getCommand()[2] << " push "
          << environment.getPushForce().x() << " " << environment.getPushForce().y() << " contacts "
          << state.contacts.to_string().substr(state.contacts.size() - definitions::END_EFFECTOR_NUMBER)
          << " divergences " << environment.getMpcDivergences() << "\n";
      }

      const auto fallReport = fallAnalysis.getReport(environment.isTerminated());
      results.fallCauses.add(fallReport);
      if(environment.isTerminated())
      {
        ++results.fallStarts[FallAnalysis::getFallStartName(fallReport.fallStart)];
        const bool hangingLeg = std::any_of(fallReport.events.begin(), fallReport.events.end(), [&](const auto& event)
        {
          return FallAnalysis::isMissedContact(event.cause) && event.cause == fallReport.cause &&
            event.value > hangingLegHeight;
        });
        if(hangingLeg) ++results.hangingLegFalls[fallReport.cause];
      }
      std::cout << getEpisodeLine(seed, episodeIndex, environment.getEpisodeStatistics(), fallReport, endEffectorNames)
        << std::flush;

      // Last decisions before the end of the episode
      if(environment.isTerminated())
      {
        ++results.falls;
        ++results.layouts[layout].falls;
        if(!lastChange.empty() && length - lastChangeDecision <= changeFallDecisions)
        {
          ++results.fallsAfterChange;
          ++results.changes[lastChange].falls;
        }

        std::vector<std::string> lines;
        std::istringstream stream(history.str());
        for(std::string line; std::getline(stream, line);) lines.push_back(line);
        std::ostringstream report;
        // Sampled command (the history has the smoothed command of the controller)
        const auto& sampledCommand = environment.getSampledCommand();
        report << "FALL " << environment.getStartPlace().name << ", decision " << length << ", command "
          << sampledCommand[0] << " " << sampledCommand[1] << " " << sampledCommand[2]
          << ": " << environment.getTerminationReason() << "\n";
        for(size_t i = lines.size() > 12 ? lines.size() - 12 : 0; i < lines.size(); ++i) report << lines[i] << "\n";
        if(endEffectorHistory)
        {
          report << "  end effectors (planned, WBC and measured contacts, search, F planned/measured, c clearance, "
            "e terrain error, td time to touchdown, fh distance to the planned foothold, r/m/a distances of the "
            "foothold, the MPC end effector and the end effector to the edge of its region):\n";
          endEffectorHistory->print(report);
        }
        std::cout << report.str() << std::flush;
      }
      ++results.episodes;
      results.decisions += length;
      ++results.terminations[environment.getStartPlace().name + ": "
        + (environment.isTerminated() ? environment.getTerminationReason() : "time limit")];
    }
    environment.setControlStepCallback({});
    results.touchdowns = touchdownStatistics.getCounters();
    return results;
  }
} // namespace

int main(int argc, char** argv)
{
  try
  {
    const size_t environmentNumber = argc > 1 ? std::stoul(argv[1]) : 1;
    const size_t episodes = argc > 2 ? std::stoul(argv[2]) : 20;
    const std::string groups = argc > 3 ? argv[3] : "all";
    const unsigned seed = argc > 4 ? static_cast<unsigned>(std::stoul(argv[4])) : 0;
    const size_t phaseChangeDecisions = argc > 5 ? std::max<size_t>(1, std::stoul(argv[5])) : 1;
    const bool randomGaits = ("," + groups + ",").find(",gaits,") != std::string::npos;
    const auto randomElements = getRandomElements(groups);
    if(randomElements.empty() && !randomGaits && groups != "none")
    {
      std::cerr << "Unknown action groups: " << groups << std::endl;
      return 1;
    }

    auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
    if(argc > 6) settings.actionFilterFactor = std::stod(argv[6]);
    const std::string simulatorConfigFile = argc > 10 ? argv[10] : std::string(SIMULATOR_CONFIG_FILE);
    auto simulatorSettings = loadMujocoSimulatorSettings(simulatorConfigFile, "mujoco_simulator_settings", false);
    const double endEffectorHistoryDuration = argc > 11 ? std::stod(argv[11]) : 0.0;
    const std::string robustness = argc > 8 ? argv[8] : "on";
    if(robustness == "off")
    {
      disableRobustness(settings, simulatorSettings);
    }
    else if(robustness != "on")
    {
      std::cerr << "Robustness has to be on or off: " << robustness << std::endl;
      return 1;
    }
    checkLeggedEnvironmentSettings(settings);
    legged_locomotion_controller::LocomotionController::Settings controllerSettings;
    const std::string mpcConfigDirectory = argc > 7 ? argv[7] : std::string(MPC_CONFIG_DIRECTORY);
    controllerSettings.taskFile = mpcConfigDirectory + "/task.info";
    controllerSettings.modelFile = mpcConfigDirectory + "/legged_model.info";
    controllerSettings.wbcFile = argc > 12 ? argv[12] : std::string(WBC_CONFIG_DIRECTORY) + "/legged_wbc.info";
    controllerSettings.urdfFile = mpcConfigDirectory + "/meldog.urdf";
    const legged_locomotion_controller::LocomotionController controller(controllerSettings);
    // Scene and its terrain map for the MPC (slow, once for all environments)
    const std::string sceneFile = argc > 9 ? argv[9] : std::string(SCENE_FILE);
    const auto terrainStart = std::chrono::steady_clock::now();
    const auto simulatorFactory = createMujocoSimulatorFactory(sceneFile, simulatorSettings,
      controller.getJointNames(), controller.getEndEffectorNames());
    std::cout << "Scene " << sceneFile << " and its terrain created in " << std::chrono::duration<double>(
      std::chrono::steady_clock::now() - terrainStart).count() << " s" << std::endl;

    std::cout << "EPISODE " << episodeColumns << std::endl;

    Results results;
    bool failed = false;
    std::mutex mutex;
    std::vector<std::thread> threads;
    for(size_t i = 0; i < environmentNumber; ++i)
    {
      threads.emplace_back([&, i]()
      {
        try
        {
          LeggedEnvironment environment(settings, controllerSettings, simulatorFactory());
          const Results part = runEpisodes(environment, episodes, randomElements, randomGaits, phaseChangeDecisions,
            seed, i * episodes, endEffectorHistoryDuration);
          const std::lock_guard<std::mutex> lock(mutex);
          results.add(part);
        }
        catch(const std::exception& e)
        {
          const std::lock_guard<std::mutex> lock(mutex);
          std::cerr << "Environment " << i << " error: " << e.what() << std::endl;
          failed = true;
        }
      });
    }
    for(auto& thread: threads) thread.join();

    const double decisions = std::max<double>(1.0, static_cast<double>(results.decisions));
    std::cout << "\nRESULT random actions: " << groups << ", environments: " << environmentNumber
      << ", episodes: " << results.episodes << ", decisions between phase changes: " << phaseChangeDecisions
      << ", action filter factor: " << settings.actionFilterFactor << ", robustness: " << robustness
      << "\nRESULT mean episode length: " << decisions / std::max<size_t>(1, results.episodes) << " of "
      << maximumEpisodeLength << " decisions"
      << "\nRESULT mean reward of a decision: " << results.reward / decisions
      << "\nRESULT MPC divergences per 100 decisions: "
      << 100.0 * static_cast<double>(results.mpcDivergences) / decisions;
    for(const auto& [reason, number]: results.terminations)
    {
      std::cout << "\nRESULT " << number << " x " << reason;
    }
    size_t changeNumber = 0;
    for(const auto& [name, counter]: results.changes) changeNumber += counter.number;
    std::cout << "\nRESULT falls: " << results.falls << ", in " << changeFallDecisions
      << " decisions after a change of the leg layout: " << results.fallsAfterChange
      << "\nRESULT changes of the leg layout: " << changeNumber << ", falls after a change: "
      << 100.0 * static_cast<double>(results.fallsAfterChange) / static_cast<double>(std::max<size_t>(1, changeNumber))
      << " %";

    // Planned touchdowns by the place of the end effector relative to the region of its foothold
    size_t touchdowns = 0;
    size_t lateTouchdowns = 0;
    for(const auto& counter: results.touchdowns)
    {
      touchdowns += counter.touchdowns;
      lateTouchdowns += counter.late;
    }
    const auto percent = [](size_t part, size_t whole)
    {
      return 100.0 * static_cast<double>(part) / static_cast<double>(std::max<size_t>(1, whole));
    };
    std::cout << "\nRESULT touchdowns: " << touchdowns << ", late (no contact " << lateTouchdownDuration
      << " s after the planned touchdown): " << lateTouchdowns << " (" << percent(lateTouchdowns, touchdowns) << " %)";
    for(size_t i = 0; i < TouchdownStatistics::CATEGORY_NUMBER; ++i)
    {
      const auto& counter = results.touchdowns[i];
      std::cout << "\nRESULT touchdowns, " << TouchdownStatistics::getCategoryNames()[i] << ": " << counter.touchdowns
        << " (" << percent(counter.touchdowns, touchdowns) << " %), late: " << counter.late << " ("
        << percent(counter.late, counter.touchdowns) << " % of them, " << percent(counter.late, lateTouchdowns)
        << " % of late touchdowns)";
    }

    // Probable causes of falls, events without a fall show how frequent they are in the normal walking
    std::cout << "\nRESULT falls with the robot";
    std::string separator = " ";
    for(const auto& [name, number]: results.fallStarts)
    {
      std::cout << separator << name << ": " << number;
      separator = ", ";
    }
    const auto fallSettings = getFallAnalysisSettings();
    std::cout << "\nRESULT falls by the probable cause, in brackets: events in " << fallSettings.window
      << " s before the start of a fall (" << results.fallCauses.falls << " falls) and in other "
      << fallSettings.window << " s windows (" << results.fallCauses.referenceWindows << ")";
    for(size_t i = 0; i < FallAnalysis::CAUSE_NUMBER; ++i)
    {
      const auto cause = static_cast<FallAnalysis::Cause>(i);
      const auto& counter = results.fallCauses.causes[i];
      std::cout << "\nRESULT falls, " << FallAnalysis::getCauseNames()[i] << ": " << counter.falls << " ("
        << percent(counter.falls, results.fallCauses.falls) << " %)";
      if(FallAnalysis::isMissedContact(cause))
      {
        std::cout << ", higher than " << hangingLegHeight << " m: " << results.hangingLegFalls[i];
      }
      if(cause != FallAnalysis::CONTROLLER_FAILED && cause != FallAnalysis::NOT_KNOWN)
      {
        std::cout << " (" << percent(counter.fallEvents, results.fallCauses.falls) << " % before falls, "
          << percent(counter.referenceEvents, results.fallCauses.referenceWindows) << " % otherwise)";
      }
    }

    // Leg layouts sorted by decisions, changes by falls (most frequent first)
    std::vector<std::pair<std::string, Counter>> layouts(results.layouts.begin(), results.layouts.end());
    std::sort(layouts.begin(), layouts.end(), [](const auto& lhs, const auto& rhs)
    {
      return lhs.second.number > rhs.second.number;
    });
    for(const auto& [name, counter]: layouts)
    {
      std::cout << "\nLAYOUT " << name << ": decisions " << counter.number << ", falls " << counter.falls
        << " (" << 100.0 * static_cast<double>(counter.falls) / static_cast<double>(counter.number)
        << " per 100 decisions)";
    }
    std::vector<std::pair<std::string, Counter>> changes(results.changes.begin(), results.changes.end());
    std::sort(changes.begin(), changes.end(), [](const auto& lhs, const auto& rhs)
    {
      return lhs.second.falls > rhs.second.falls ||
        (lhs.second.falls == rhs.second.falls && lhs.second.number > rhs.second.number);
    });
    for(size_t i = 0; i < std::min<size_t>(changes.size(), 20); ++i)
    {
      std::cout << "\nCHANGE " << changes[i].first << ": " << changes[i].second.number << " times, falls "
        << changes[i].second.falls;
    }
    std::cout << std::endl;
    return failed ? 1 : 0;
  }
  catch(const std::exception& e)
  {
    std::cerr << "Error: " << e.what() << std::endl;
    return 1;
  }
}
