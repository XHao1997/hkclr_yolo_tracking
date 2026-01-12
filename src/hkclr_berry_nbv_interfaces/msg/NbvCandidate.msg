# Candidate viewpoint for NBV planning
# Convention:
#   - pose is expressed in header.frame_id (typically "world" or "map")
#   - score: higher is better
#   - costs: lower is better (optional decomposition)

std_msgs/Header header

uint32 candidate_id
geometry_msgs/Pose pose

float32 score

# Optional: cost decomposition (set to -1.0 if not computed)
float32 travel_cost          # e.g., path length / time / joint motion
float32 collision_cost       # e.g., predicted collision penalty
float32 visibility_gain      # e.g., expected info gain / coverage (higher better)

# Feasibility flags
bool feasible
string infeasible_reason
