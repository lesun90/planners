#include "le_planners/bench/runner.hpp"

#include "le_planners/core/config.hpp"

#include <google/protobuf/text_format.h>

#include <fcntl.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>

namespace le_planners::bench
{
    namespace fs = std::filesystem;
    using Clock  = std::chrono::steady_clock;

    std::string RunOutcome::Status() const
    {
        if(result)
            return result->status();
        if(killed)
            return "killed";
        if(signal != 0)
            return "crashed";
        return "error";
    }

    namespace
    {
        struct Running
        {
            std::size_t       index = 0;
            pid_t             pid   = -1;
            Clock::time_point start;
            RunOutcome        outcome;
            std::string       result_path;
        };

        double MaxRssMb(const struct rusage& ru)
        {
#ifdef __APPLE__
            return static_cast<double>(ru.ru_maxrss) / (1024.0 * 1024.0);  // bytes
#else
            return static_cast<double>(ru.ru_maxrss) / 1024.0;  // kilobytes
#endif
        }

        std::optional<config::RunResult> ReadResult(const std::string& path)
        {
            std::ifstream in(path);
            if(!in)
                return std::nullopt;
            std::stringstream ss;
            ss << in.rdbuf();
            config::RunResult r;
            if(!google::protobuf::TextFormat::ParseFromString(ss.str(), &r))
                return std::nullopt;
            return r;
        }

        /// fork + exec le_demo with stdout/stderr redirected to the log file.
        pid_t Launch(const RunSpec& spec, const RunnerOptions& opt, const BenchPlan& plan, const std::string& log_path,
                     const std::string& result_path)
        {
            std::vector<std::string> args{opt.le_demo,
                                          "--config=" + spec.config_path,
                                          "--seed=" + std::to_string(spec.seed),
                                          "--viz=none",
                                          "--result=" + result_path,
                                          // No LOG(INFO): the planners' per-iteration messages cost time.
                                          "--minloglevel=1"};
            if(plan.deterministic)
                args.push_back("--deterministic");
            std::vector<char*> argv;
            for(auto& a : args)
                argv.push_back(a.data());
            argv.push_back(nullptr);

            const pid_t pid = ::fork();
            if(pid < 0)
                throw ConfigError(std::string("fork failed: ") + std::strerror(errno));
            if(pid == 0)
            {
                for(const auto& [k, v] : opt.env)
                    ::setenv(k.c_str(), v.c_str(), 1);
                const int fd = ::open(log_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
                if(fd >= 0)
                {
                    ::dup2(fd, STDOUT_FILENO);
                    ::dup2(fd, STDERR_FILENO);
                    ::close(fd);
                }
                if(opt.le_demo.find('/') != std::string::npos)
                    ::execv(argv[0], argv.data());
                else
                    ::execvp(argv[0], argv.data());
                std::fprintf(stderr, "le_bench: cannot run %s: %s\n", argv[0], std::strerror(errno));
                ::_exit(127);
            }
            return pid;
        }
    }

    void RunAll(const BenchPlan& plan, const RunnerOptions& opt, const std::atomic<bool>& stop,
                const std::function<void(std::size_t, const RunOutcome&)>& on_done)
    {
        fs::create_directories(plan.out_dir / "logs");
        fs::create_directories(plan.out_dir / "results");
        const int jobs = std::max(1, opt.jobs);

        std::vector<Running> running;
        std::size_t          next = 0;
        while(true)
        {
            while(!stop && next < plan.runs.size() && static_cast<int>(running.size()) < jobs)
            {
                const RunSpec& spec = plan.runs[next];
                Running        r;
                r.index               = next++;
                r.outcome.log_path    = (plan.out_dir / "logs" / (spec.id + ".log")).string();
                r.result_path         = (plan.out_dir / "results" / (spec.id + ".textproto")).string();
                std::error_code ec;
                fs::remove(r.result_path, ec);  // never read a stale result
                r.start = Clock::now();
                r.pid   = Launch(spec, opt, plan, r.outcome.log_path, r.result_path);
                running.push_back(std::move(r));
            }
            if(running.empty())
                break;

            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            for(auto it = running.begin(); it != running.end();)
            {
                int           status = 0;
                struct rusage ru{};
                const pid_t   done = ::wait4(it->pid, &status, WNOHANG, &ru);
                const double  elapsed = std::chrono::duration<double>(Clock::now() - it->start).count();
                if(done == 0)
                {
                    if(elapsed > plan.kill_after && !it->outcome.killed)
                    {
                        ::kill(it->pid, SIGKILL);
                        it->outcome.killed = true;
                    }
                    ++it;
                    continue;
                }
                RunOutcome& o     = it->outcome;
                o.process_seconds = elapsed;
                if(done > 0)
                {
                    o.max_rss_mb = MaxRssMb(ru);
                    if(WIFEXITED(status))
                        o.exit_code = WEXITSTATUS(status);
                    else if(WIFSIGNALED(status))
                        o.signal = WTERMSIG(status);
                }
                o.result = ReadResult(it->result_path);
                on_done(it->index, o);
                it = running.erase(it);
            }
        }
    }
}
