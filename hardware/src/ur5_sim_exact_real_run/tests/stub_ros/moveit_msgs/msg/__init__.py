from stubbag import msg, srv, Bag
Constraints = msg("Constraints")
DisplayTrajectory = msg("DisplayTrajectory")
JointConstraint = msg("JointConstraint")
RobotState = msg("RobotState")
PlanningScene = msg("PlanningScene")
RobotTrajectory = msg("RobotTrajectory")
CollisionObject = msg("CollisionObject", ADD=0, REMOVE=1)
PlanningSceneComponents = msg("PlanningSceneComponents", WORLD_OBJECT_NAMES=8)
