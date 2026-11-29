/**
 * @file SimulatedRobot/RoboCupCtrl.cpp
 *
 * This file implements the class RoboCupCtrl.
 *
 * @author Thomas Röfer
 * @author Kai Spiess
 * @author Colin Graf
 */

#include "RoboCupCtrl.h"
#include "ConsoleRoboCupCtrl.h"
#include "ControllerRobot.h"
#include "RobotConsole.h"
#include "Visualization/PaintMethods3DOpenGL.h"
#include "Platform/File.h"
#include "Platform/Time.h"
#include "Framework/Settings.h"
#include "TestUtils.h"

#include <QApplication>
#include <MainWindow.h>
#include <QTimer>
#include <QVariantMap>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iomanip>

#ifdef MACOS
#define TOLERANCE (3.f * simStepLength)
#else
#define TOLERANCE simStepLength
#endif

RoboCupCtrl* RoboCupCtrl::controller = nullptr;
SimRobot::Application* RoboCupCtrl::application = nullptr;

// A scene reset unloads this controller. Carry only the trial number and log clock
// through Qt, never the robot, physics, ball model or policy state.
static constexpr char keeperContinuation[] = "bhumanKeeperDrillContinuation";

RoboCupCtrl::RoboCupCtrl(SimRobot::Application& application)
  : gameController()
{
  Thread::nameCurrentThread("Main");

  controller = this;
  RoboCupCtrl::application = &application;
  Q_INIT_RESOURCE(Controller);
}

bool RoboCupCtrl::compile()
{
  static_assert(static_cast<int>(SimRobotCore3::scene) != static_cast<int>(SimRobotCore2D::scene),
                "The kinds 'scene' must be different to distinguish between simulation cores.");

  // find simulation object
  SimRobotCore2D::Scene* scene2D = nullptr;
  SimRobotCore3::Scene* scene = static_cast<SimRobotCore3::Scene*>(application->resolveObject("RoboCup", SimRobotCore3::scene));
  if(!scene)
  {
    scene2D = static_cast<SimRobotCore2D::Scene*>(application->resolveObject("RoboCup", SimRobotCore2D::scene));
    if(!scene2D)
      return false;
    is2D = true;
  }
  else
  {
    paintMethods3D = new PaintMethods3DOpenGL;
    scene->registerDrawingManager(*paintMethods3D);
    is2D = false;
  }

  // initialize simulated time and step length
  Time::initialize();
  simStepLength = static_cast<float>(is2D ? scene2D->getStepLength() : scene->getStepLength()) * 1000.f;
  delayTime = simStepLength;

  // Load test state if available
  std::string scenePath = application->getFilePath().toStdString();
  gameController.setTestDirPath(TestUtils::generateTestDirPath(scenePath));
  if(application->isSimResetting())
  {
    gameController.loadTest();
  }

  // Get colors of first and second team
  std::array<GameController::TeamInfo, 2> teamInfos{{{5, Settings::TeamColor::black, Settings::TeamColor::purple}, {70, Settings::TeamColor::red, Settings::TeamColor::blue}}};
  SimRobot::Object* teamInfosObject = application->resolveObject("RoboCup.teams", is2D ? static_cast<int>(SimRobotCore2D::compound) : static_cast<int>(SimRobotCore3::compound));
  if(teamInfosObject)
  {
    ASSERT(application->getObjectChildCount(*teamInfosObject) == 2);
    for(unsigned i = 0; i < 2; ++i)
    {
      SimRobot::Object* teamObject = application->getObjectChild(*teamInfosObject, i);
      ASSERT(application->getObjectChildCount(*teamObject) == 3);

      const auto getChildName = [teamObject](int i)
      {
        const QString& fullName = application->getObjectChild(*teamObject, i)->getFullName();
        return fullName.mid(fullName.lastIndexOf('.') + 1).toStdString();
      };

      const auto parseTeamNumber = [](const std::string& name)
      {
        const unsigned long number = std::strtoul(name.c_str(), nullptr, 10);
        ASSERT(number >= 0 && number < 256);
        return static_cast<uint8_t>(number);
      };

      const auto parseTeamColor = [](const std::string& name)
      {
        const int color = TypeRegistry::getEnumValue(typeid(Settings::TeamColor).name(), name);
        ASSERT(color != -1);
        return static_cast<Settings::TeamColor>(color);
      };
      teamInfos[i].number = parseTeamNumber(getChildName(0));
      teamInfos[i].fieldPlayerColor = parseTeamColor(getChildName(1));
      teamInfos[i].goalkeeperColor = parseTeamColor(getChildName(2));
    }
  }

  if(gameController.isTestActive())
  {
    auto teamNumbers = gameController.getTestParameters().teamNumbers;
    if(teamNumbers[0] == teamNumbers[1])
    {
      FAIL("Both teams have the same team number: " << teamNumbers[0]);
      teamNumbers[1] = (teamNumbers[0] + 1) % 256;
    }
    teamInfos[0].number = static_cast<uint8_t>(teamNumbers[0]);
    teamInfos[1].number = static_cast<uint8_t>(teamNumbers[1]);
  }

  gameController.setTeamInfos(teamInfos);

  std::string location = "Default";
  SimRobot::Object* locationObject = application->resolveObject("RoboCup.location", is2D ? static_cast<int>(SimRobotCore2D::compound) : static_cast<int>(SimRobotCore3::compound));
  if(locationObject)
  {
    ASSERT(application->getObjectChildCount(*locationObject) == 1);
    const QString& fullNameLocation = application->getObjectChild(*locationObject, 0u)->getFullName();
    location = fullNameLocation.mid(fullNameLocation.lastIndexOf('.') + 1).toUtf8().constData();
    if(!QDir(QString(File::getBHDir()) + "/Config/Locations/" + QString::fromStdString(location)).exists())
    {
      FAIL("Location \"" << location << "\" does not exist.");
      location = "Default";
    }
  }

  const std::string defaultScenario = is2D ? "2D" : "Default";
  std::array<std::string, 2> scenarios = {defaultScenario, defaultScenario};
  SimRobot::Object* scenariosObject = application->resolveObject("RoboCup.scenarios", is2D ? static_cast<int>(SimRobotCore2D::compound) : static_cast<int>(SimRobotCore3::compound));
  if(scenariosObject)
  {
    const unsigned count = application->getObjectChildCount(*scenariosObject);
    ASSERT(count == 1 || count == 2);
    for(unsigned i = 0; i < count; ++i)
    {
      const QString& fullNameScenario = application->getObjectChild(*scenariosObject, i)->getFullName();
      scenarios[i] = fullNameScenario.mid(fullNameScenario.lastIndexOf('.') + 1).toUtf8().constData();
      if(!QDir(QString(File::getBHDir()) + "/Config/Scenarios/" + QString::fromStdString(scenarios[i])).exists())
      {
        FAIL("Scenario \"" << scenarios[i] << "\" does not exist.");
        scenarios[i] = defaultScenario;
      }
    }
    if(count != 2)
      scenarios[1] = scenarios[0];
  }

  // get interfaces to simulated objects
  SimRobot::Object* group = application->resolveObject("RoboCup.robots", is2D ? static_cast<int>(SimRobotCore2D::compound) : static_cast<int>(SimRobotCore3::compound));

  const Settings::RobotType robotType = getRobotType();
  std::string robotName = TypeRegistry::getEnumName(robotType);
  robotName[0] &= ~0x20;
  robotName = "Simulated" + robotName;
  for(unsigned currentRobot = 0, count = application->getObjectChildCount(*group); currentRobot < count; ++currentRobot)
  {
    SimRobot::Object* robot = application->getObjectChild(*group, currentRobot);
    const QString& fullName = robot->getFullName();
    const bool firstTeam = SimulatedRobot::isFirstTeam(robot);
    robots.push_back(new ControllerRobot(Settings(robotName,
                                                  simStepLength * 0.001f,
                                                  robotType,
                                                  teamInfos[firstTeam ? 0 : 1].number,
                                                  teamInfos[firstTeam ? 0 : 1].fieldPlayerColor,
                                                  teamInfos[firstTeam ? 0 : 1].goalkeeperColor,
                                                  SimulatedRobot::getNumber(robot) - (firstTeam ? 0 : SimulatedRobot::robotsPerTeam),
                                                  location, scenarios[firstTeam ? 0 : 1],
                                                  0),
                                         fullName.mid(fullName.lastIndexOf('.') + 1).toUtf8().constData(),
                                         static_cast<ConsoleRoboCupCtrl*>(this)));
  }
  const SimRobot::Object* balls = application->resolveObject("RoboCup.balls", is2D ? static_cast<int>(SimRobotCore2D::compound) : static_cast<int>(SimRobotCore3::compound));
  if(balls)
  {
    SimulatedRobot::setBall(application->getObjectChild(*balls, 0));
    if(is2D)
    {
      SimRobotCore2D::Geometry* ballGeom = static_cast<SimRobotCore2D::Geometry*>(application->resolveObject("RoboCup.balls.ball.DiskGeometry", SimRobotCore2D::geometry));
      if(ballGeom)
        ballGeom->registerCollisionCallback(*this);
    }
    else
    {
      SimRobotCore3::Geometry* ballGeom = static_cast<SimRobotCore3::Geometry*>(application->resolveObject("RoboCup.balls.ball.SphereGeometry", SimRobotCore3::geometry));
      if(ballGeom)
        ballGeom->registerCollisionCallback(*this);
    }
  }
  gameController.loadBallSpecification();

  const QVariantMap continuation = qApp->property(keeperContinuation).toMap();
  qApp->setProperty(keeperContinuation, QVariant()); // one-shot: a manual reset starts at shot 1
  if(!is2D && application->resolveObject("RoboCup.keeperDrill", SimRobotCore3::compound))
  {
    drillKeeper = static_cast<SimRobotCore3::Body*>(application->resolveObject("RoboCup.robots.robot1", SimRobotCore3::body));
    drillBall = static_cast<SimRobotCore3::Body*>(application->resolveObject("RoboCup.balls.ball", SimRobotCore3::body));
    if(!drillKeeper || !drillBall || !drillKeeper->getPose(drillHomePosition, drillHomeRotation))
      return false;
    if(application->isSimResetting() && continuation.value("scene").toString() == application->getFilePath())
    {
      drillShot = continuation.value("trial").toUInt();
      drillSeriesOffsetMs = continuation.value("elapsed").toUInt();
    }
    gameController.automatic = bit(GameController::trueGameState);
  }

  initSpeedTelemetry();

  return true;
}

RoboCupCtrl::~RoboCupCtrl()
{
  if(speedTelemetryFile.is_open())
    speedTelemetryFile.close();
  qDeleteAll(views);
  SimulatedRobot::setBall(nullptr);
  Time::deinitialize();
  delete paintMethods3D;
  controller = nullptr;
  application = nullptr;
}

void RoboCupCtrl::addView(SimRobot::Object* object, const SimRobot::Object* parent, int flags)
{
  views.append(object);
  application->registerObject(*this, *object, parent, flags | SimRobot::Flag::showParent);
}

void RoboCupCtrl::addView(SimRobot::Object* object, const QString& categoryName, int flags)
{
  SimRobot::Object* category = application->resolveObject(categoryName);
  if(!category)
  {
    qsizetype p = categoryName.lastIndexOf('.');
    category = addCategory(categoryName.mid(p + 1), categoryName.left(p));
  }
  addView(object, category, flags);
}

void RoboCupCtrl::removeView(SimRobot::Object* object)
{
  views.removeOne(object);

  // Determine parent category
  const QString fullName = object->getFullName();
  const auto lio = fullName.lastIndexOf('.');
  const QString parentName = fullName.left(lio);
  SimRobot::Object* parent = nullptr;
  for(SimRobot::Object* object : views)
    if(object->getFullName() == parentName && dynamic_cast<Category*>(object))
      parent = object;

  // Has parent category still children?
  if(parent)
  {
    const QString siblingStart = parentName + ".";
    for(SimRobot::Object* object : views)
      if(object->getFullName().startsWith(siblingStart))
      {
        parent = nullptr;
        break;
      }
  }

  application->unregisterObject(*object);
  delete object;

  // If parent category does not have children anymore, it is removed as well.
  if(parent)
    removeView(parent);
}

SimRobot::Object* RoboCupCtrl::addCategory(const QString& name, const SimRobot::Object* parent, const char* icon)
{
  SimRobot::Object* category = new Category(name, parent ? parent->getFullName() + "." + name : name, icon ? icon : ":/Icons/icons8-folder-50.png");
  views.append(category);
  application->registerObject(*this, *category, parent, SimRobot::Flag::windowless | SimRobot::Flag::hidden);
  return category;
}

SimRobot::Object* RoboCupCtrl::addCategory(const QString& name, const QString& parentName)
{
  SimRobot::Object* parent = application->resolveObject(parentName);
  if(!parent)
  {
    const auto lio = parentName.lastIndexOf('.');
    QString subParentName = parentName.left(lio);
    QString name = parentName.mid(lio + 1);
    parent = addCategory(name, subParentName);
  }
  return addCategory(name, parent);
}

Settings::RobotType RoboCupCtrl::getRobotType() const
{
  SimRobot::Object* robotTypeObject = application->resolveObject("RoboCup.robot type", is2D ? static_cast<int>(SimRobotCore2D::compound) : static_cast<int>(SimRobotCore3::compound));
  if(robotTypeObject)
  {
    ASSERT(application->getObjectChildCount(*robotTypeObject) == 1);
    const QString& robotTypeFullName = application->getObjectChild(*robotTypeObject, 0)->getFullName();
    const std::string robotTypeName = robotTypeFullName.mid(robotTypeFullName.lastIndexOf('.') + 1).toUtf8().constData();
    int robotTypeValue = TypeRegistry::getEnumValue(typeid(Settings::RobotType).name(), robotTypeName.c_str());
    if(robotTypeValue != -1)
      return static_cast<Settings::RobotType>(robotTypeValue);
    else
      FAIL("Robot type \"" << robotTypeName << "\" does not exist.");
  }
  return Settings::k1;
}

void RoboCupCtrl::start()
{
#ifdef WINDOWS
  VERIFY(timeBeginPeriod(1) == TIMERR_NOERROR);
#endif
  DebugSenderBase::terminating = false;
  for(ControllerRobot* robot : robots)
    robot->start();
}

void RoboCupCtrl::stop()
{
  DebugSenderBase::terminating = true;
  for(ControllerRobot* robot : robots)
    robot->announceStop();
  for(ControllerRobot* robot : robots)
  {
    robot->stop();
    delete robot;
  }
  controller = nullptr;
#ifdef WINDOWS
  VERIFY(timeEndPeriod(1) == TIMERR_NOERROR);
#endif
}

void RoboCupCtrl::update()
{
  if(delayTime != 0.f)
  {
    float t = static_cast<float>(Time::getRealSystemTime());
    lastTime += delayTime;
    if(lastTime > t) // simulation is running faster then rt
    {
      if(lastTime > t + TOLERANCE)
        Thread::sleep(int(lastTime - t - TOLERANCE));
    }
    else if(t > lastTime + TOLERANCE) // slower then rt
      lastTime = t - TOLERANCE;
  }

  SimulatedRobot::applyBallFriction(ballFriction);

  gameController.update();

  for(ControllerRobot* robot : robots)
    robot->update();

  if(drillKeeper)
    updateKeeperDrill();

  if(speedTelemetryFile.is_open())
    updateSpeedTelemetry();

  Time::addSimulatedTime(static_cast<int>(simStepLength + 0.5f));
}

void RoboCupCtrl::initSpeedTelemetry()
{
  if(speedTelemetryFile.is_open())
    speedTelemetryFile.close();
  lastTelemetrySamples.clear();
  hasSpeedTelemetryStart = false;
  nextSpeedTelemetryOffsetMs = 0;
  speedTelemetryIntervalMs = 20;

  std::string logPath;
  if(const char* envPath = std::getenv("BH_SPEED_LOG_PATH"); envPath && *envPath)
    logPath = envPath;
  else if(application->resolveObject("RoboCup.speedTelemetry", is2D ? static_cast<int>(SimRobotCore2D::compound) : static_cast<int>(SimRobotCore3::compound)))
    logPath = "speed_telemetry.csv";
  else
    return;

  if(const char* envInterval = std::getenv("BH_SPEED_SAMPLE_MS"); envInterval && *envInterval)
  {
    const long parsed = std::strtol(envInterval, nullptr, 10);
    if(parsed >= 1)
      speedTelemetryIntervalMs = static_cast<unsigned>(parsed);
  }

  speedTelemetryFile.open(logPath, std::ios::out | (drillSeriesOffsetMs ? std::ios::app : std::ios::trunc));
  if(!speedTelemetryFile.is_open())
  {
    std::fprintf(stderr, "Failed to open BH_SPEED_LOG_PATH: %s\n", logPath.c_str());
    return;
  }

  if(speedTelemetryFile.tellp() == std::streampos(0))
    speedTelemetryFile << "time_ms,robot,team,number,x_mm,y_mm,z_mm,rot_rad,"
                          "vx_phys_mm_s,vy_phys_mm_s,speed_phys_mm_s,"
                          "vx_fd_mm_s,vy_fd_mm_s,speed_fd_mm_s,upright\n";
  speedTelemetryFile << std::fixed << std::setprecision(2);
  speedTelemetryFile.flush();
}

void RoboCupCtrl::updateSpeedTelemetry()
{
  const unsigned nowMs = Time::getCurrentSystemTime();
  if(!hasSpeedTelemetryStart)
  {
    speedTelemetryStartMs = nowMs;
    hasSpeedTelemetryStart = true;
  }

  const unsigned elapsedMs = nowMs - speedTelemetryStartMs;
  if(elapsedMs < nextSpeedTelemetryOffsetMs)
    return;

  while(nextSpeedTelemetryOffsetMs <= elapsedMs)
    nextSpeedTelemetryOffsetMs += speedTelemetryIntervalMs;

  for(const ControllerRobot* robot : robots)
  {
    const LocalConsole* local = robot->getLocalConsole();
    const SimulatedRobot* simRobot = local ? local->getSimulatedRobot() : nullptr;
    if(!simRobot || !simRobot->getRobot())
      continue;

    Pose2f pose;
    const bool upright = simRobot->getPose2f(pose);
    const Vector3f pos3D = simRobot->getPosition3D();
    const Vector2f velPhys = simRobot->getVelocity2f();

    Vector2f velFd = Vector2f::Zero();
    const auto prev = lastTelemetrySamples.find(robot);
    if(prev != lastTelemetrySamples.end() && nowMs > prev->second.timeMs)
    {
      const float dtSec = static_cast<float>(nowMs - prev->second.timeMs) * 0.001f;
      velFd = (pose.translation - prev->second.pose.translation) / dtSec;
    }
    lastTelemetrySamples[robot] = {pose, nowMs};

    speedTelemetryFile << drillSeriesOffsetMs + elapsedMs << ','
                       << robot->getName() << ','
                       << (simRobot->isFirstTeam() ? 1 : 2) << ','
                       << simRobot->getPlayerNumber() << ','
                       << pose.translation.x() << ','
                       << pose.translation.y() << ','
                       << pos3D.z() << ','
                       << std::setprecision(5) << pose.rotation << ',' << std::setprecision(2)
                       << velPhys.x() << ','
                       << velPhys.y() << ','
                       << velPhys.norm() << ','
                       << velFd.x() << ','
                       << velFd.y() << ','
                       << velFd.norm() << ','
                       << (upright ? 1 : 0) << '\n';
  }
  speedTelemetryFile.flush();
}

void RoboCupCtrl::updateKeeperDrill()
{
  // World coordinates in metres. Team one defends the positive-x goal on MField.
  struct Shot { float speed; float startY; float targetY; float lift; };
  static constexpr Shot shots[] = {
    {2.f, 0.9f, 0.9f, 0.f}, {2.f, -0.9f, -0.9f, 0.f},
    {3.5f, 1.8f, 0.95f, 0.f}, {3.5f, -1.8f, -0.95f, 0.f},
    {5.f, -0.8f, 1.05f, 0.f}, {5.f, 0.8f, -1.05f, 0.f},
    {5.f, 1.05f, 1.05f, 0.f}, {5.f, -1.05f, -1.05f, 0.f},
    {3.5f, 0.f, 0.8f, 1.2f}, {3.5f, 0.f, -0.8f, 1.2f},
    {5.f, 1.5f, 0.f, 0.f}, {5.f, -1.5f, 0.f, 0.f},
  };
  // Stationary rebounds inside, 35 cm beyond, and 65 cm beyond the front of the goal area.
  static constexpr float clearanceBallX[] = {6.3f, 5.675f, 5.375f};
  constexpr unsigned numTrials = std::size(shots) + std::size(clearanceBallX);
  if(drillShot == numTrials)
    return;

  constexpr float goalX = 6.975f;
  constexpr float goalAreaFrontX = 6.025f;
  constexpr float goalAreaHalfWidth = 1.975f;
  constexpr float startX = 3.5f;
  constexpr float ballRadius = 0.095f;
  const bool clearance = drillShot >= std::size(shots);
  const Shot shot = clearance ? Shot{} : shots[drillShot];
  const float launchX = clearance ? clearanceBallX[drillShot - std::size(shots)] : startX;
  const unsigned finishAt = keeperDrillLaunchTime + (clearance ? 9000 : 4200);

  const unsigned previousTime = drillTime;
  drillTime += static_cast<unsigned>(simStepLength + 0.5f);
  if(previousTime < keeperDrillLaunchTime && drillTime >= keeperDrillLaunchTime)
  {
    // The fresh robot had the same 2.5 s to settle, but its gait can drift during
    // that time. Restore the scene pose and zero all body/joint velocities BEFORE
    // releasing the ball. Log the pose read back from physics, not the requested pose.
    drillKeeper->move(drillHomePosition, drillHomeRotation);
    drillKeeper->resetDynamics();
    float p[3], r[3][3];
    VERIFY(drillKeeper->getPose(p, r));
    const float* v = drillKeeper->getVelocity();
    std::printf("KEEPER_START,%u,%.6f,%.6f,%.6f,%.4f,%.6f,%.6f,%.6f,%.6f\n", drillShot + 1,
                p[0], p[1], p[2], std::atan2(r[0][1], r[0][0]) * 180.f / Constants::pi, v[0], v[1], v[2], r[2][2]);
    std::fflush(stdout);
    const Vector3f position(launchX, shot.startY, ballRadius + 0.002f);
    const Vector2f horizontal = Vector2f(goalX - launchX, shot.targetY - shot.startY).normalized(shot.speed);
    const Vector3f velocity(horizontal.x(), horizontal.y(), shot.lift);
    drillBall->move(position.data());
    drillBall->resetDynamics();
    drillBall->setVelocity(velocity.data());
  }
  else if(previousTime >= keeperDrillLaunchTime)
  {
    const float* ball = drillBall->getPosition();
    const float* keeper = drillKeeper->getPosition();
    drillGoal |= ball[0] > goalX + ballRadius && std::abs(ball[1]) < 1.25f - ballRadius && ball[2] < 1.6f - ballRadius;
    const Vector2f outside(std::max({goalAreaFrontX - keeper[0], keeper[0] - goalX, 0.f}),
                           std::max(0.f, std::abs(keeper[1]) - goalAreaHalfWidth));
    drillMaxOutside = std::max(drillMaxOutside, outside.norm());
    drillCleared |= clearance && drillContact && ball[0] < launchX - 1.f;
    drillFall |= keeper[2] < 0.35f;
    drillPeakSideSpeed = std::max(drillPeakSideSpeed, std::abs(drillKeeper->getVelocity()[1]));
  }

  if(drillTime >= finishAt)
  {
    if(clearance)
      std::printf("KEEPER_CLEAR,%.2f,%d,%d,%.3f,%d\n", goalAreaFrontX - launchX, drillContact, drillCleared, drillMaxOutside, drillFall);
    else
      std::printf("KEEPER_SHOT,%u,%.1f,%.2f,%.1f,%d,%d,%d,%d,%.2f\n", drillShot + 1, shot.speed, shot.targetY, shot.lift,
                  drillGoal, drillContact, drillMaxOutside > 0.f, drillFall, drillPeakSideSpeed);
    if(++drillShot == numTrials)
    {
      std::puts("KEEPER_DRILL_DONE");
      gameController.finished();
    }
    std::fflush(stdout);

    // Advance only after the result was recorded. Recreate the scene between
    // attempts (including clearances), exactly as for the very first shot.
    if(drillShot < numTrials)
    {
      qApp->setProperty(keeperContinuation, QVariantMap{{"scene", application->getFilePath()},
                                                        {"trial", drillShot}, {"elapsed", drillSeriesOffsetMs + drillTime}});
      QTimer::singleShot(0, static_cast<MainWindow*>(application), SLOT(simReset()));
      drillKeeper = nullptr; // No more scoring/collisions while Qt dispatches the reset.
    }
  }
}

void RoboCupCtrl::collided(SimRobotCore3::Geometry&, SimRobotCore3::Geometry& geom2)
{
  SimRobotCore3::Body* body = geom2.getParentBody();
  if(!body)
    return;
  body = body->getRootBody();
  if(body == drillKeeper && drillTime >= keeperDrillLaunchTime)
    drillContact = true;
  controller->gameController.setLastBallContactRobot(body);
}

void RoboCupCtrl::collided(SimRobotCore2D::Geometry&, SimRobotCore2D::Geometry& geom2)
{
  SimRobotCore2D::Body* body = geom2.getParentBody();
  if(!body)
    return;
  body = body->getRootBody();
  controller->gameController.setLastBallContactRobot(body);
}
