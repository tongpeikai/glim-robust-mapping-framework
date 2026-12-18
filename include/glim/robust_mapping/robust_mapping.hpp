#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

namespace glim::robust {

struct DegeneracyReport { bool finite=true; bool degenerate=false; double condition_number=1.0; double min_eigenvalue=0.0; std::array<double,6> weak_direction{}; };
DegeneracyReport analyze_hessian(const std::array<double,36>& hessian, double eigenvalue_threshold=1e-6, double condition_limit=1e6);

struct BudgetConfig { std::size_t min_points=200; std::size_t max_points=100000; double target_latency_ms=30.0; double ewma_alpha=0.2; };
class PointCloudBudgetController {
 public: explicit PointCloudBudgetController(BudgetConfig c={}); std::size_t update(std::size_t observed_points, double latency_ms, double registration_error, bool enabled=true);
 private: BudgetConfig c_; double latency_=-1; double error_=-1; std::size_t budget_;
};

struct Keyframe { std::uint64_t id=0; std::size_t bytes=0; double coverage=0; double redundancy=0; double age=0; std::size_t references=0; };
class KeyframeBudget { public: explicit KeyframeBudget(std::size_t byte_budget); void add(Keyframe); std::vector<std::uint64_t> evictable(double now); void clear(); std::size_t estimated_bytes() const; private: std::size_t limit_, bytes_=0; std::vector<Keyframe> frames_; };

enum class ConstraintDecision { Accept, Downweight, Reject, Defer };
struct ConstraintResult { ConstraintDecision decision; double weight; std::string reason; };
ConstraintResult guard_constraint(double overlap, double residual, double prediction_error, std::size_t duplicate_count=0);

enum class TemporalStatus { Covered, Missing, Unordered, Duplicate, NonFinite };
struct TemporalResult { TemporalStatus status; double coverage=0; std::string reason; };
TemporalResult check_temporal(double scan_begin, double scan_end, const std::vector<double>& imu_times);

enum class TaskKind { Odometry, StateUpdate, Submap, Optimization };
class BackpressureScheduler { public: explicit BackpressureScheduler(std::size_t max_depth=32); bool submit(TaskKind, std::uint64_t id); bool pop(TaskKind&, std::uint64_t&); std::size_t depth() const; std::size_t max_depth_seen() const; private: mutable std::mutex m_; std::size_t limit_, max_seen_=0; std::deque<std::pair<TaskKind,std::uint64_t>> q_; };

struct Event { std::uint64_t id; std::string type; double value; std::string detail; };
class Diagnostics { public: explicit Diagnostics(std::size_t capacity=4096); void record(Event e); bool write_csv(const std::string&) const; bool write_json(const std::string&) const; std::size_t size() const; private: std::size_t capacity_; mutable std::mutex m_; std::deque<Event> events_; };
Diagnostics& runtime_diagnostics();

enum class FaultKind { SparseCloud, DegenerateGeometry, BadConstraint, MissingImu, QueueBurst };
struct ReplaySummary { std::size_t injected=0; std::size_t detected=0; std::size_t rejected=0; };
ReplaySummary replay_faults(std::uint32_t seed, std::size_t frames, Diagnostics* diagnostics=nullptr);

} // namespace glim::robust
