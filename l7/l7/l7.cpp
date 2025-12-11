#include <iostream>
#include <vector>
#include <random>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <cmath>
#include <string>
#include <locale>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

using namespace std;

enum class AgentState {
    HEALTHY,
    INFECTED,
    ZOMBIE,
    RECOVERED
};

struct Agent {
    int id;
    double pos_x, pos_y;
    double dir_x, dir_y;
    double speed;
    double base_speed;
    AgentState status;
    double view_radius;
    double view_angle_deg;
    int time_move_left;
    bool is_fleeing;
    int incubation_left;
    vector<Agent*> visible_agents;
};

class SimulationEngine {
private:
    int n_agents;
    int m_infected;
    double field_size;
    double view_radius;
    double base_speed;
    int inc_min, inc_max;
    int move_min, move_max;
    int max_time;
    mt19937 rng;
    
    vector<Agent> agents;
    int current_time;
    const double min_angle_deg = 90.0;
    const double max_angle_deg = 150.0;
    
    static double lerp(double a, double b, double t) {
        return a + (b - a) * t;
    }
    
    static double normalize_angle_rad(double angle) {
        while (angle <= -M_PI) angle += 2.0 * M_PI;
        while (angle > M_PI) angle -= 2.0 * M_PI;
        return angle;
    }
    
    static double distance_squared(const Agent& a, const Agent& b) {
        double dx = a.pos_x - b.pos_x;
        double dy = a.pos_y - b.pos_y;
        return dx * dx + dy * dy;
    }
    
    void initialize_agents() {
        agents.clear();
        agents.reserve(n_agents);
        
        uniform_real_distribution<double> pos_dist(0.0, field_size);
        uniform_real_distribution<double> angle_dist(0.0, 2.0 * M_PI);
        uniform_real_distribution<double> t_dist(0.0, 1.0);
        uniform_int_distribution<int> move_dist(move_min, move_max);
        
        for (int i = 0; i < n_agents; ++i) {
            Agent a;
            a.id = i;
            a.pos_x = pos_dist(rng);
            a.pos_y = pos_dist(rng);
            double angle = angle_dist(rng);
            a.dir_x = cos(angle);
            a.dir_y = sin(angle);
            a.view_angle_deg = lerp(min_angle_deg, max_angle_deg, t_dist(rng));
            a.view_radius = view_radius;
            a.status = AgentState::HEALTHY;
            a.base_speed = base_speed;
            a.speed = base_speed;
            a.time_move_left = move_dist(rng);
            a.incubation_left = 0;
            a.is_fleeing = false;
            agents.push_back(a);
        }
        
        vector<int> indices(n_agents);
        for (int i = 0; i < n_agents; ++i) {
            indices[i] = i;
        }
        shuffle(indices.begin(), indices.end(), rng);
        
        uniform_int_distribution<int> inc_dist(inc_min, inc_max);
        int infected_count = min(m_infected, n_agents);
        for (int i = 0; i < infected_count; ++i) {
            int idx = indices[i];
            agents[idx].status = AgentState::INFECTED;
            agents[idx].speed = agents[idx].base_speed * 0.9;
            agents[idx].incubation_left = inc_dist(rng);
        }
    }
    
    void update_visibility() {
        for (auto& agent : agents) {
            agent.visible_agents.clear();
        }
        
        for (size_t i = 0; i < agents.size(); ++i) {
            Agent& a1 = agents[i];
            for (size_t j = 0; j < agents.size(); ++j) {
                if (i == j) continue;
                
                Agent& a2 = agents[j];
                double dx = a2.pos_x - a1.pos_x;
                double dy = a2.pos_y - a1.pos_y;
                double dist = sqrt(dx * dx + dy * dy);
                
                double dir_len = sqrt(a1.dir_x * a1.dir_x + a1.dir_y * a1.dir_y);
                double ux = a1.dir_x / (dir_len + 1e-12);
                double uy = a1.dir_y / (dir_len + 1e-12);
                double vx = dx / (dist + 1e-12);
                double vy = dy / (dist + 1e-12);
                double dot = ux * vx + uy * vy;
                dot = max(-1.0, min(1.0, dot));
                double angle_between_deg = acos(dot) * 180.0 / M_PI;
                
                double eff_radius = a1.view_radius;
                double eff_angle = a1.view_angle_deg;
                if (a1.status == AgentState::ZOMBIE) {
                    eff_radius *= 1.1;
                    eff_angle *= 0.75;
                }
                
                if (dist <= eff_radius && angle_between_deg <= eff_angle / 2.0) {
                    a1.visible_agents.push_back(&a2);
                }
            }
        }
    }
    
    void update_directions_for_agents() {
        for (auto& agent : agents) {
            if (agent.status == AgentState::HEALTHY) {
                vector<Agent*> seen_zombies;
                for (auto* visible : agent.visible_agents) {
                    if (visible->status == AgentState::ZOMBIE) {
                        seen_zombies.push_back(visible);
                    }
                }
                
                if (seen_zombies.empty()) {
                    agent.is_fleeing = false;
                    agent.speed = agent.base_speed;
                } else {
                    int left_count = 0, right_count = 0;
                    for (auto* z : seen_zombies) {
                        double dx = z->pos_x - agent.pos_x;
                        double dy = z->pos_y - agent.pos_y;
                        double angle_to_z = atan2(dy, dx);
                        double dir_angle = atan2(agent.dir_y, agent.dir_x);
                        double diff = normalize_angle_rad(angle_to_z - dir_angle);
                        if (diff > 0) right_count++;
                        else left_count++;
                    }
                    
                    if (left_count > 0 && right_count > 0) {
                        double angle = atan2(agent.dir_y, agent.dir_x) + M_PI;
                        agent.dir_x = cos(angle);
                        agent.dir_y = sin(angle);
                    } else if (right_count > 0) {
                        double cur_angle = atan2(agent.dir_y, agent.dir_x);
                        double turn = (agent.view_angle_deg / 2.0 + 5.0) * M_PI / 180.0;
                        double new_angle = cur_angle - turn;
                        agent.dir_x = cos(new_angle);
                        agent.dir_y = sin(new_angle);
                    } else {
                        double cur_angle = atan2(agent.dir_y, agent.dir_x);
                        double turn = (agent.view_angle_deg / 2.0 + 5.0) * M_PI / 180.0;
                        double new_angle = cur_angle + turn;
                        agent.dir_x = cos(new_angle);
                        agent.dir_y = sin(new_angle);
                    }
                    
                    agent.is_fleeing = true;
                    agent.speed = agent.base_speed * 1.25;
                }
            } else if (agent.status == AgentState::ZOMBIE) {
                vector<Agent*> seen_healthy;
                for (auto* visible : agent.visible_agents) {
                    if (visible->status == AgentState::HEALTHY) {
                        seen_healthy.push_back(visible);
                    }
                }
                
                if (!seen_healthy.empty()) {
                    Agent* nearest = *min_element(seen_healthy.begin(), seen_healthy.end(),
                        [&agent](Agent* a, Agent* b) {
                            return distance_squared(agent, *a) < distance_squared(agent, *b);
                        });
                    double dx = nearest->pos_x - agent.pos_x;
                    double dy = nearest->pos_y - agent.pos_y;
                    double len = sqrt(dx * dx + dy * dy) + 1e-12;
                    agent.dir_x = dx / len;
                    agent.dir_y = dy / len;
                }
                agent.is_fleeing = false;
                agent.speed = agent.base_speed * 0.85;
            } else if (agent.status == AgentState::INFECTED) {
                agent.is_fleeing = false;
                agent.speed = agent.base_speed * 0.9;
            } else if (agent.status == AgentState::RECOVERED) {
                agent.is_fleeing = false;
                agent.speed = agent.base_speed;
            }
        }
    }
    
    void update_positions() {
        for (auto& agent : agents) {
            double dx = agent.dir_x;
            double dy = agent.dir_y;
            double len = sqrt(dx * dx + dy * dy);
            if (len < 1e-12) {
                dx = 1.0;
                dy = 0.0;
                len = 1.0;
            }
            dx /= len;
            dy /= len;
            double step = agent.speed;
            agent.pos_x += dx * step;
            agent.pos_y += dy * step;
            
            if (agent.pos_x < 0) {
                agent.pos_x = -agent.pos_x;
                agent.dir_x = -agent.dir_x;
            } else if (agent.pos_x > field_size) {
                agent.pos_x = 2 * field_size - agent.pos_x;
                agent.dir_x = -agent.dir_x;
            }
            
            if (agent.pos_y < 0) {
                agent.pos_y = -agent.pos_y;
                agent.dir_y = -agent.dir_y;
            } else if (agent.pos_y > field_size) {
                agent.pos_y = 2 * field_size - agent.pos_y;
                agent.dir_y = -agent.dir_y;
            }
            
            agent.time_move_left = max(0, agent.time_move_left - 1);
        }
    }
    
    void process_infections() {
        uniform_int_distribution<int> inc_dist(inc_min, inc_max);
        
        for (auto& zombie : agents) {
            if (zombie.status != AgentState::ZOMBIE) continue;
            
            double action_radius = zombie.view_radius * 0.93;
            double action_angle_deg = zombie.view_angle_deg * 0.93;
            
            for (auto& target : agents) {
                if (target.status != AgentState::HEALTHY) continue;
                
                double dx = target.pos_x - zombie.pos_x;
                double dy = target.pos_y - zombie.pos_y;
                double dist = sqrt(dx * dx + dy * dy);
                if (dist > action_radius) continue;
                
                double dir_len = sqrt(zombie.dir_x * zombie.dir_x + zombie.dir_y * zombie.dir_y);
                double ux = zombie.dir_x / (dir_len + 1e-12);
                double uy = zombie.dir_y / (dir_len + 1e-12);
                double vx = dx / (dist + 1e-12);
                double vy = dy / (dist + 1e-12);
                double dot = max(-1.0, min(1.0, ux * vx + uy * vy));
                double angle_between_deg = acos(dot) * 180.0 / M_PI;
                
                if (angle_between_deg <= action_angle_deg / 2.0) {
                    target.status = AgentState::INFECTED;
                    target.incubation_left = inc_dist(rng);
                    target.speed = target.base_speed * 0.9;
                }
            }
        }
    }
    
    void process_recovered() {
        uniform_real_distribution<double> prob_dist(0.0, 1.0);
        
        for (auto& recovered : agents) {
            if (recovered.status != AgentState::RECOVERED) continue;
            
            bool touched = false;
            for (auto& zombie : agents) {
                if (zombie.status != AgentState::ZOMBIE) continue;
                
                double action_radius = zombie.view_radius * 0.93;
                double dx = recovered.pos_x - zombie.pos_x;
                double dy = recovered.pos_y - zombie.pos_y;
                double dist = sqrt(dx * dx + dy * dy);
                if (dist > action_radius) continue;
                
                double dir_len = sqrt(zombie.dir_x * zombie.dir_x + zombie.dir_y * zombie.dir_y);
                double ux = zombie.dir_x / (dir_len + 1e-12);
                double uy = zombie.dir_y / (dir_len + 1e-12);
                double vx = dx / (dist + 1e-12);
                double vy = dy / (dist + 1e-12);
                double dot = max(-1.0, min(1.0, ux * vx + uy * vy));
                double angle_between_deg = acos(dot) * 180.0 / M_PI;
                double action_angle_deg = zombie.view_angle_deg * 0.93;
                
                if (angle_between_deg <= action_angle_deg / 2.0) {
                    touched = true;
                    break;
                }
            }
            
            if (touched && prob_dist(rng) < 0.25) {
                recovered.status = AgentState::ZOMBIE;
                recovered.speed = recovered.base_speed * 0.85;
            }
        }
    }
    
    void update_incubation() {
        for (auto& agent : agents) {
            if (agent.status == AgentState::INFECTED) {
                agent.incubation_left = max(0, agent.incubation_left - 1);
                if (agent.incubation_left <= 0) {
                    agent.status = AgentState::ZOMBIE;
                    agent.speed = agent.base_speed * 0.85;
                }
            }
        }
    }
    
    void simulation_step() {
        uniform_real_distribution<double> angle_dist(0.0, 2.0 * M_PI);
        uniform_int_distribution<int> move_dist(move_min, move_max);
        uniform_real_distribution<double> prob_dist(0.0, 1.0);
        
        for (auto& agent : agents) {
            if (agent.time_move_left <= 0) {
                double angle = angle_dist(rng);
                agent.dir_x = cos(angle);
                agent.dir_y = sin(angle);
                agent.time_move_left = move_dist(rng);
            }
        }
        
        for (auto& agent : agents) {
            if (agent.status == AgentState::ZOMBIE && prob_dist(rng) < 0.01) {
                agent.status = AgentState::RECOVERED;
                agent.speed = agent.base_speed;
            }
        }
        
        update_visibility();
        update_directions_for_agents();
        update_positions();
        process_infections();
        process_recovered();
        update_incubation();
    }
    
public:
    SimulationEngine(int n, int m, double field_sz, double view_r, double speed,
                     int inc_min_val, int inc_max_val, int move_min_val, int move_max_val,
                     int max_t, unsigned int seed)
        : n_agents(n)
        , m_infected(min(m, n))
        , field_size(field_sz)
        , view_radius(view_r)
        , base_speed(speed)
        , inc_min(inc_min_val)
        , inc_max(inc_max_val)
        , move_min(move_min_val)
        , move_max(move_max_val)
        , max_time(max_t)
        , rng(seed)
        , current_time(0)
    {
        initialize_agents();
    }
    
    int run() {
        current_time = 0;
        while (current_time < max_time) {
            simulation_step();
            current_time++;
            
            bool has_healthy = false;
            for (const auto& agent : agents) {
                if (agent.status == AgentState::HEALTHY) {
                    has_healthy = true;
                    break;
                }
            }
            if (!has_healthy) {
                return current_time;
            }
        }
        return max_time;
    }
};

int main() {
    setlocale(LC_ALL, "Russian");
    ios::sync_with_stdio(false);
    cout.precision(10);
    
    const double field_size = 100.0;
    const double view_radius = 8.0;
    const double base_speed = 1.0;
    const int max_time = 2000;
    
    const int inc_min = 30;
    const int inc_max = 80;
    const int move_min = 10;
    const int move_max = 60;
    
    vector<int> n_values = {20, 30, 60, 120};
    vector<int> m_values = {2, 4, 6, 8};
    const int exp_count = 1000;
    
    ofstream output_file("result_table.csv");
    output_file << "n,m,experiments,avg_time_to_all_zombies,median,stdev,percent_all_infected\n";
    output_file.close();
    
    random_device rd;
    mt19937 global_rng(rd());
    
    for (int n : n_values) {
        for (int m : m_values) {
            double total_time = 0.0;
            double total_time_sq = 0.0;
            int success_count = 0;
            vector<int> time_results;
            
            cout << "Конфигурация: n=" << n << ", m=" << m 
                 << " для " << exp_count <<" экспериментов\n";
            
            for (int exp = 0; exp < exp_count; ++exp) {
                unsigned int seed = global_rng();
                SimulationEngine sim(n, m, field_size, view_radius, base_speed,
                                    inc_min, inc_max, move_min, move_max, max_time, seed);
                
                int time_to_all = sim.run();
                time_results.push_back(time_to_all);
                
                total_time += time_to_all;
                total_time_sq += static_cast<double>(time_to_all) * time_to_all;
                if (time_to_all < max_time) {
                    success_count++;
                }
            }
            
            double avg = total_time / exp_count;
            double mean_sq = total_time_sq / exp_count;
            double variance = max(0.0, mean_sq - avg * avg);
            double stdev = sqrt(variance);
            
            sort(time_results.begin(), time_results.end());
            int median = time_results[exp_count / 2];
            double percent_all = (success_count / static_cast<double>(exp_count)) * 100.0;
            
            cout << "Результаты для n=" << n << ", m=" << m << ":\n";
            cout << "  Среднее время: " << fixed << setprecision(2) << avg << "\n";
            cout << "  Медиана: " << median << "\n";
            cout << "  Стандартное отклонение: " << setprecision(2) << stdev << "\n";
            cout << "  Процент полного заражения: " << setprecision(1) << percent_all << "%\n";
            cout << "\n";
            
            output_file.open("result_table.csv", ios::app);
            output_file << n << "," << m << "," << exp_count << ","
                       << fixed << setprecision(4) << avg << ","
                       << median << ","
                       << setprecision(4) << stdev << ","
                       << setprecision(2) << percent_all << "\n";
            output_file.close();
        }
    }
    
    cout << "Завершено\n";
    return 0;
}
