#include "le_planners/tamp/classical_planner.hpp"

#include "le_planners/core/config.hpp"

#include <glog/logging.h>

#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace le_planners::tamp
{
    namespace fs = std::filesystem;

    namespace
    {
        std::string FindScript(const std::string& configured)
        {
            std::vector<std::string> candidates;
            if(!configured.empty())
                candidates.push_back(configured);
            if(const char* env = std::getenv("LE_FAST_DOWNWARD"))
                candidates.emplace_back(env);
            candidates.emplace_back("/opt/fast-downward/fast-downward.py");
            for(const auto& c : candidates)
            {
                std::error_code ec;
                if(fs::is_regular_file(c, ec))
                    return c;
            }
            throw ConfigError("fast-downward not found (set tamp options `fast_downward`, $LE_FAST_DOWNWARD, or "
                              "install it at /opt/fast-downward; the Docker image does this)");
        }

        /// RAII temporary directory.
        class TempDir
        {
        public:
            TempDir()
            {
                // mkdtemp picks a unique name atomically; no randomness from us,
                // so nothing here can perturb a run.
                std::string tmpl = (fs::temp_directory_path() / "le_fd_XXXXXX").string();
                if(::mkdtemp(tmpl.data()) == nullptr)
                    throw ConfigError("cannot create a temporary directory for fast-downward: " +
                                      std::string(std::strerror(errno)));
                path_ = tmpl;
            }
            ~TempDir()
            {
                std::error_code ec;
                fs::remove_all(path_, ec);
            }
            TempDir(const TempDir&)            = delete;
            TempDir& operator=(const TempDir&) = delete;
            [[nodiscard]] const fs::path& Path() const { return path_; }

        private:
            fs::path path_;
        };

        /// fork + chdir + execvp (no shell). Returns the exit status, or -1.
        int Run(const std::vector<std::string>& argv, const fs::path& cwd)
        {
            std::vector<char*> args;
            for(const auto& a : argv)
                args.push_back(const_cast<char*>(a.c_str()));
            args.push_back(nullptr);
            const pid_t pid = ::fork();
            if(pid < 0)
                return -1;
            if(pid == 0)
            {
                if(::chdir(cwd.c_str()) != 0)
                    ::_exit(127);
                // Keep our stdout for le_demo's own result: fast-downward logs go to stderr.
                if(::dup2(STDERR_FILENO, STDOUT_FILENO) < 0)
                    ::_exit(127);
                ::execvp(args[0], args.data());
                ::_exit(127);
            }
            int status = 0;
            while(::waitpid(pid, &status, 0) < 0)
                if(errno != EINTR)
                    return -1;
            return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
        }
    }

    FastDownward::FastDownward(std::string script, std::string alias) : script_(FindScript(script)), alias_(std::move(alias)) {}

    std::optional<ClassicalPlan> FastDownward::Plan(const std::string& domain_pddl, const std::string& problem_pddl)
    {
        TempDir dir;
        const auto domain  = dir.Path() / "domain.pddl";
        const auto problem = dir.Path() / "problem.pddl";
        const auto plan    = dir.Path() / "sas_plan";
        std::ofstream(domain) << domain_pddl;
        std::ofstream(problem) << problem_pddl << "\n";

        // Portfolio aliases (for example seq-opt-fdss-1) refuse to run without a
        // time limit. A fixed limit keeps the portfolio's time slices the same on
        // every call, whatever is left of the run's own budget.
        const std::vector<std::string> argv{"python3",
                                            script_,
                                            "--overall-time-limit",
                                            "60s",
                                            "--plan-file",
                                            plan.string(),
                                            "--alias",
                                            alias_,
                                            "--log-level",
                                            "warning",
                                            domain.string(),
                                            problem.string()};
        const int code = Run(argv, dir.Path());
        // fast-downward exit codes: 0 = plan found; 10/11/12 = unsolvable / search incomplete.
        if(code != 0)
        {
            VLOG(1) << "fast-downward exited with code " << code;
            return std::nullopt;
        }
        // Anytime aliases (for example seq-sat-lama-2011) write sas_plan.1,
        // sas_plan.2, ...; each plan is better than the one before. Use the last.
        fs::path plan_file = plan;
        for(int i = 1; fs::exists(plan.string() + "." + std::to_string(i)); ++i)
            plan_file = plan.string() + "." + std::to_string(i);
        std::ifstream in(plan_file);
        if(!in)
            return std::nullopt;
        std::stringstream ss;
        ss << in.rdbuf();
        return ParsePlan(ss.str());
    }

    ClassicalPlan FastDownward::ParsePlan(const std::string& text)
    {
        ClassicalPlan      p;
        std::istringstream in(text);
        std::string        line;
        while(std::getline(in, line))
        {
            if(line.empty())
                continue;
            if(line[0] == ';')
            {
                const auto pos = line.find("cost =");
                if(pos != std::string::npos)
                    p.cost = std::stod(line.substr(pos + 6));
                continue;
            }
            const auto open  = line.find('(');
            const auto close = line.rfind(')');
            if(open == std::string::npos || close == std::string::npos || close <= open)
                continue;
            std::istringstream words(line.substr(open + 1, close - open - 1));
            GroundAction       a;
            words >> a.name;
            for(std::string w; words >> w;)
                a.args.push_back(w);
            p.actions.push_back(std::move(a));
        }
        return p;
    }
}
