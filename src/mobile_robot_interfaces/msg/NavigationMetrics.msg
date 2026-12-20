# Identification de la mission.
std_msgs/Header header
string run_id
string navigation_level
string scenario
uint32 repetition

# Réussite et efficacité de la navigation.
bool success
uint32 waypoints_reached
float64 mission_duration
float64 distance_traveled

# Sécurité de la navigation.
int32 collision_count
float64 min_obstacle_distance

# Consommation des ressources informatiques.
float64 mean_cpu_percent
float64 mean_ram_mb

# Informations complémentaires.
float64 real_time_factor
