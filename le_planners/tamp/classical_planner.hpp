#pragma once
// Classical (PDDL) planner interface and the fast-downward implementation.
// fast-downward runs as a child process (no shell) in a private temporary
// directory.

#include <optional>
#include <string>
#include <vector>

namespace le_planners::tamp
{
    /// One ground action of a plan, e.g. {"move", {"r0", "r1", "d0"}}.
    struct GroundAction
    {
        std::string              name;
        std::vector<std::string> args;
    };

    struct ClassicalPlan
    {
        std::vector<GroundAction> actions;
        double                    cost = 0;
    };

    class ClassicalPlanner
    {
    public:
        virtual ~ClassicalPlanner() = default;
        /// Plan for `problem_pddl` in `domain_pddl`. nullopt if no plan was found.
        [[nodiscard]] virtual std::optional<ClassicalPlan> Plan(const std::string& domain_pddl,
                                                                const std::string& problem_pddl) = 0;
    };

    class FastDownward : public ClassicalPlanner
    {
    public:
        /// `script`: fast-downward.py (empty: $LE_FAST_DOWNWARD, then /opt/fast-downward/fast-downward.py).
        FastDownward(std::string script, std::string alias);
        [[nodiscard]] std::optional<ClassicalPlan> Plan(const std::string& domain_pddl,
                                                        const std::string& problem_pddl) override;
        /// Path of the fast-downward script that will be run (throws if none exists).
        [[nodiscard]] const std::string& Script() const { return script_; }

        /// Parses a fast-downward `sas_plan` file body ("(move r0 r1 d0)" lines, "; cost = 7 ...").
        [[nodiscard]] static ClassicalPlan ParsePlan(const std::string& text);

    private:
        std::string script_;
        std::string alias_;
    };
}
