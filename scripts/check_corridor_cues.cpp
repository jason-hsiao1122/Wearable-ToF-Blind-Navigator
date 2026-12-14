#include <cstdio>
#include "../arduino/tf/cue_planner.h"

int main() {
  CuePlanner::Planner planner;
  float now, yaw, distance, azimuth;
  int state;
  while (scanf("%f %f %d %f %f", &now, &yaw, &state, &distance, &azimuth) == 5) {
    SceneV3::Risks risks;
    if (state == 5) {
      SceneV3::Params params;
      params.sensorFwdM = params.sensorUpM = 0;
      SceneV3::Scene scene(params);
      BodyPose::Pose pose;
      pose.speed = 0.5f;
      scene.observe({now, true, distance, 90, 0, 0, false, 0}, pose, false, 0, true);
      risks = scene.assess(now, pose);
    } else {
      risks.hasObstacle = state == 1 || state == 2;
      risks.hasDrop = state == 3;
      auto& selected = state == 3 ? risks.drop : risks.obstacle;
      selected.level = state == 2 ? 2 : 1;
      selected.band = SceneV3::Band::Body;
      selected.fx = distance;
      selected.azimuthDeg = azimuth;
      selected.ttcS = state == 2 ? 2 : 4;
      selected.x = distance;
      selected.y = 0.25f;
      selected.H = 0.85f;
    }
    auto cue = planner.plan(now, state != 0, state == 4 ? "imu" : nullptr, risks, yaw);
    printf("%s %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n", CuePlanner::typeName(cue.type), cue.rawAzimuthDeg,
           cue.azimuthDeg, cue.distanceM, cue.intervalS, cue.targetX, cue.targetY, cue.targetZ);
  }
}
