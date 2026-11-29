#include "capstone_fleet/planner.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace capstone_fleet {
namespace {
using Cost = long long;

// Венгерский алгоритм для прямоугольной матрицы: строк не больше столбцов.
// Нулевой столбец служит корнем очередного увеличивающего пути.
std::vector<std::size_t> hungarian(const std::vector<std::vector<Cost>> &costs) {
  const auto rows = costs.size(), columns = costs.front().size();
  std::vector<Cost> row_potential(rows + 1), column_potential(columns + 1);
  std::vector<std::size_t> owner(columns + 1), predecessor(columns + 1);
  const auto infinity = std::numeric_limits<Cost>::max() / 4;
  for (std::size_t row = 1; row <= rows; ++row) {
    owner[0] = row;
    std::size_t column = 0;
    std::vector<Cost> slack(columns + 1, infinity);
    std::vector<bool> used(columns + 1, false);
    do {
      used[column] = true;
      const auto current_row = owner[column];
      Cost delta = infinity;
      std::size_t next = 0;
      for (std::size_t candidate = 1; candidate <= columns; ++candidate) {
        if (used[candidate]) continue;
        const Cost reduced = costs[current_row - 1][candidate - 1] -
                             row_potential[current_row] - column_potential[candidate];
        if (reduced < slack[candidate]) {
          slack[candidate] = reduced;
          predecessor[candidate] = column;
        }
        if (slack[candidate] < delta) {
          delta = slack[candidate];
          next = candidate;
        }
      }
      for (std::size_t candidate = 0; candidate <= columns; ++candidate) {
        if (used[candidate]) {
          row_potential[owner[candidate]] += delta;
          column_potential[candidate] -= delta;
        } else {
          slack[candidate] -= delta;
        }
      }
      column = next;
    } while (owner[column] != 0);
    do {
      const auto previous = predecessor[column];
      owner[column] = owner[previous];
      column = previous;
    } while (column != 0);
  }
  return owner;
}
}  // namespace

AssignmentResult minimum_cost_assignment(const std::vector<std::vector<int>> &costs) {
  AssignmentResult result;
  if (costs.empty()) return result;
  const auto robots = costs.size(), jobs = costs.front().size();
  if (robots > 1000 || jobs > 1000) throw std::invalid_argument("assignment matrix too large");
  int maximum_cost = 0;
  for (const auto &row : costs) {
    if (row.size() != jobs) throw std::invalid_argument("ragged assignment matrix");
    for (int cost : row) maximum_cost = std::max(maximum_cost, cost);
  }
  if (jobs == 0) return result;

  // Фиктивные заявки разрешают оставить робота свободным. Штраф больше суммы
  // всех реальных стоимостей: сначала максимум назначений, затем минимум пути.
  // Запрещённая пара дороже любого полностью фиктивного назначения.
  const Cost idle_cost = static_cast<Cost>(std::min(robots, jobs)) * maximum_cost + 1;
  const Cost forbidden_cost = (static_cast<Cost>(robots) + 1) * idle_cost;
  std::vector<std::vector<Cost>> augmented(robots, std::vector<Cost>(jobs + robots, idle_cost));
  for (std::size_t robot = 0; robot < robots; ++robot)
    for (std::size_t job = 0; job < jobs; ++job)
      augmented[robot][job] = costs[robot][job] < 0 ? forbidden_cost : costs[robot][job];

  const auto owner = hungarian(augmented);
  Cost total = 0;
  for (std::size_t job = 0; job < jobs; ++job) {
    if (owner[job + 1] == 0) continue;
    const auto robot = owner[job + 1] - 1;
    result.assignments.push_back({robot, job, costs[robot][job]});
    total += costs[robot][job];
  }
  std::sort(result.assignments.begin(), result.assignments.end(), [](const auto &a, const auto &b) {
    return a.robot < b.robot;
  });
  if (total > std::numeric_limits<int>::max()) throw std::overflow_error("assignment total cost overflow");
  result.total_cost = static_cast<int>(total);
  return result;
}
}  // namespace capstone_fleet
