#include "le_planners/bench/report.hpp"

#include "le_planners/core/config.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <tuple>

namespace le_planners::bench
{
    namespace
    {
        std::string Fmt(const double v, const int precision = 3)
        {
            if(std::isnan(v))
                return "-";
            std::ostringstream ss;
            ss << std::fixed << std::setprecision(precision) << v;
            return ss.str();
        }

        std::string FmtTime(const TimeQuantile& q, const double limit)
        {
            return q.censored ? "> " + Fmt(limit, 0) : Fmt(q.value, 2);
        }

        /// CSV field, quoted when needed (RFC 4180).
        std::string Csv(const std::string& s)
        {
            if(s.find_first_of(",\"\n") == std::string::npos)
                return s;
            std::string out = "\"";
            for(const char c : s)
                out += c == '"' ? std::string("\"\"") : std::string(1, c);
            return out + "\"";
        }

        std::ofstream OpenOut(const std::filesystem::path& path)
        {
            std::ofstream out(path);
            if(!out)
                throw ConfigError("cannot write " + path.string());
            return out;
        }

        RunSample Sample(const RunRow& r)
        {
            RunSample s;
            s.solved     = r.outcome.Solved();
            s.error      = r.outcome.IsError();
            s.max_rss_mb = r.outcome.max_rss_mb;
            if(r.outcome.result)
            {
                s.seconds     = r.outcome.result->seconds();
                s.path_length = r.outcome.result->path_length();
                s.iterations  = static_cast<double>(r.outcome.result->iterations());
            }
            else
                s.seconds = r.outcome.process_seconds;
            return s;
        }
    }

    void WriteRunsCsv(const std::vector<RunRow>& rows, const std::filesystem::path& path)
    {
        std::set<std::string> metric_names;
        for(const auto& r : rows)
            if(r.outcome.result)
                for(const auto& [k, v] : r.outcome.result->metrics())
                    metric_names.insert(k);

        auto out = OpenOut(path);
        out << "planner,scene,seed,status,solved,seconds,process_seconds,iterations,stop_reason,path_length,"
               "solution_steps,num_robots,max_rss_mb,exit_code,signal,fingerprint,config";
        for(const auto& m : metric_names)
            out << "," << Csv("m:" + m);
        out << "\n" << std::setprecision(10);
        for(const auto& r : rows)
        {
            const auto& o   = r.outcome;
            const auto* res = o.result ? &*o.result : nullptr;
            out << Csv(r.spec.planner) << "," << Csv(r.spec.scene) << "," << r.spec.seed << "," << o.Status() << ","
                << (o.Solved() ? 1 : 0) << "," << (res ? res->seconds() : o.process_seconds) << "," << o.process_seconds
                << "," << (res ? std::to_string(res->iterations()) : "") << "," << (res ? res->stop_reason() : "") << ","
                << (res ? res->path_length() : 0.0) << "," << (res ? std::to_string(res->solution_steps()) : "") << ","
                << (res ? std::to_string(res->num_robots()) : "") << "," << o.max_rss_mb << "," << o.exit_code << ","
                << o.signal << "," << (res ? res->fingerprint() : "") << "," << Csv(r.spec.config_path);
            for(const auto& m : metric_names)
            {
                out << ",";
                if(res)
                    if(const auto it = res->metrics().find(m); it != res->metrics().end())
                        out << it->second;
            }
            out << "\n";
        }
    }

    std::vector<SummaryRow> Summarize(const BenchPlan& plan, const std::vector<RunRow>& rows)
    {
        std::vector<std::string> scenes = plan.scenes;
        if(scenes.size() > 1)
            scenes.push_back("all");

        std::vector<SummaryRow> out;
        for(const auto& scene : scenes)
        {
            std::vector<SummaryRow> group;
            for(const auto& planner : plan.planners)
            {
                std::vector<RunSample> samples;
                for(const auto& r : rows)
                    if(r.spec.planner == planner && (scene == "all" || r.spec.scene == scene))
                        samples.push_back(Sample(r));
                if(!samples.empty())
                    group.push_back(SummaryRow{scene, planner, bench::Summarize(samples, plan.time_limit)});
            }
            // Rank: more solved first, then faster median, then faster mean when solved.
            auto key = [](const SummaryRow& r)
            {
                const double mean = std::isnan(r.summary.solved_time_mean) ? 1e300 : r.summary.solved_time_mean;
                return std::tuple{-r.summary.success_rate, r.summary.time_median.value, mean};
            };
            std::stable_sort(group.begin(), group.end(), [&](const auto& a, const auto& b) { return key(a) < key(b); });
            for(std::size_t i = 0; i < group.size(); ++i)
                group[i].rank = static_cast<int>(i) + 1;
            out.insert(out.end(), group.begin(), group.end());
        }
        return out;
    }

    void WriteSummaryCsv(const std::vector<SummaryRow>& summary, const std::filesystem::path& path)
    {
        auto out = OpenOut(path);
        out << "scene,rank,planner,runs,solved,errors,success_rate,time_q25,time_median,time_q75,time_median_censored,"
               "solved_time_mean,path_length_mean,iterations_median,max_rss_mb\n"
            << std::setprecision(10);
        for(const auto& r : summary)
        {
            const auto& s = r.summary;
            out << Csv(r.scene) << "," << r.rank << "," << Csv(r.planner) << "," << s.runs << "," << s.solved << ","
                << s.errors << "," << s.success_rate << "," << s.time_q25.value << "," << s.time_median.value << ","
                << s.time_q75.value << "," << (s.time_median.censored ? 1 : 0) << "," << s.solved_time_mean << ","
                << s.path_length_mean << "," << s.iterations_median << "," << s.max_rss_mb_max << "\n";
        }
    }

    std::string SummaryMarkdown(const BenchPlan& plan, const std::vector<SummaryRow>& summary, const std::size_t completed_runs)
    {
        std::ostringstream md;
        const std::size_t  seeds = plan.planners.empty() || plan.scenes.empty()
                                       ? 0
                                       : plan.runs.size() / (plan.planners.size() * plan.scenes.size());
        md << "# Benchmark `" << plan.bench.name() << "`\n\n"
           << completed_runs << " of " << plan.runs.size() << " runs: " << plan.planners.size() << " planners x "
           << plan.scenes.size() << " scenes x " << seeds << " seeds. Limit per run: ";
        if(std::isfinite(plan.time_limit))
            md << Fmt(plan.time_limit, 0) << " s";
        else
            md << "no time limit";
        if(plan.bench.termination().has_max_iterations())
            md << ", " << plan.bench.termination().max_iterations() << " iterations";
        md << ".\n\n"
           << "Ranked by success rate, then median time. Times are planner wall-clock seconds (roadmap included). "
              "The median and quartiles are over all runs; a run that did not solve counts at the limit, so `> limit` "
              "means fewer than that share of runs solved. Path length and mean time are over solved runs.\n";

        std::string scene;
        for(const auto& r : summary)
        {
            if(r.scene != scene)
            {
                scene = r.scene;
                md << "\n## " << (scene == "all" ? std::string("All scenes") : "Scene `" + scene + "`") << "\n\n"
                   << "| # | planner | solved | median s [q25, q75] | mean s (solved) | path length | iterations | peak MB | "
                      "errors |\n"
                   << "|---|---|---|---|---|---|---|---|---|\n";
            }
            const auto& s = r.summary;
            md << "| " << r.rank << " | " << r.planner << " | " << s.solved << "/" << s.runs << " ("
               << Fmt(100.0 * s.success_rate, 0) << "%) | " << FmtTime(s.time_median, plan.time_limit) << " ["
               << FmtTime(s.time_q25, plan.time_limit) << ", " << FmtTime(s.time_q75, plan.time_limit) << "] | "
               << Fmt(s.solved_time_mean, 2) << " | " << Fmt(s.path_length_mean, 1) << " | " << Fmt(s.iterations_median, 0)
               << " | " << Fmt(s.max_rss_mb_max, 0) << " | " << s.errors << " |\n";
        }
        return md.str();
    }
}
