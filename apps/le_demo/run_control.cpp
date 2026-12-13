#include "run_control.hpp"

#include <glog/logging.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace le_demo
{
    RunControl::RunControl(std::string socket_path, const long pause_at, std::function<void()> stop,
                           std::function<bool()> stopped)
        : socket_path_(std::move(socket_path)), pause_at_(pause_at), stop_(std::move(stop)), stopped_(std::move(stopped))
    {
        if(socket_path_.empty())
            return;
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        if(socket_path_.size() >= sizeof(addr.sun_path))
            throw std::runtime_error("control socket path too long: " + socket_path_);
        std::strncpy(addr.sun_path, socket_path_.c_str(), sizeof(addr.sun_path) - 1);
        std::error_code ec;
        std::filesystem::create_directories(std::filesystem::path(socket_path_).parent_path(), ec);
        ::unlink(socket_path_.c_str());
        listen_fd_ = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if(listen_fd_ < 0 || ::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
           ::listen(listen_fd_, 8) != 0)
            throw std::runtime_error("cannot open the control socket " + socket_path_ + ": " + std::strerror(errno));
        server_ = std::thread([this] { Serve(); });
    }

    RunControl::~RunControl()
    {
        quit_ = true;
        if(server_.joinable())
            server_.join();
        if(listen_fd_ >= 0)
        {
            ::close(listen_fd_);
            ::unlink(socket_path_.c_str());
        }
    }

    double RunControl::Seconds() const
    {
        return std::chrono::duration<double>(Clock::now() - start_).count() - PausedSeconds();
    }

    double RunControl::PausedSeconds() const
    {
        std::lock_guard lock(mutex_);
        auto            paused = paused_;
        if(waiting_)
            paused += Clock::now() - pause_start_;
        return std::chrono::duration<double>(paused).count();
    }

    void RunControl::Tick()
    {
        std::unique_lock lock(mutex_);
        ++iteration_;
        if(pause_at_ >= 0 && iteration_ - 1 == pause_at_)
        {
            mode_ = Mode::kPaused;
            // Not under mutex_: the viewer's glog sink reads Seconds().
            const long i = iteration_;
            lock.unlock();
            LOG(INFO) << "paused before iteration " << i << " (--pause_at=" << pause_at_ << ")";
            lock.lock();
        }
        if(mode_ == Mode::kStepping && left_ == 0)
            mode_ = Mode::kPaused;
        if(mode_ == Mode::kPaused)
        {
            if(before_wait)
            {
                lock.unlock();
                before_wait();
                lock.lock();
            }
            waiting_     = true;
            pause_start_ = Clock::now();
            // Ctrl-C must end a pause too, so look at stopped_ now and then.
            while(mode_ == Mode::kPaused && !(stopped_ && stopped_()))
                wake_.wait_for(lock, std::chrono::milliseconds(100));
            paused_ += Clock::now() - pause_start_;
            waiting_ = false;
            if(mode_ == Mode::kPaused)
                mode_ = Mode::kRunning;  // stopped while paused
        }
        if(mode_ == Mode::kStepping)
            --left_;
    }

    void RunControl::SetPhase(const std::string& phase)
    {
        std::lock_guard lock(mutex_);
        phase_ = phase;
        mode_  = Mode::kRunning;
        left_  = 0;
    }

    std::string RunControl::State() const
    {
        const char* state = mode_ == Mode::kPaused ? "paused" : mode_ == Mode::kStepping ? "stepping" : "running";
        std::ostringstream out;
        out << R"({"phase": ")" << phase_ << R"(", "state": ")" << state << R"(", "iteration": )" << iteration_
            << R"(, "left": )" << left_ << "}";
        return out.str();
    }

    std::string RunControl::Command(const std::string& line)
    {
        std::istringstream in(line);
        std::string        cmd;
        in >> cmd;
        {
            std::lock_guard lock(mutex_);
            if(phase_ != "planning" && cmd != "status")
                return State();  // nothing to control after planning
            if(cmd == "pause")
                mode_ = Mode::kPaused;
            else if(cmd == "step")
            {
                long n = 1;
                in >> n;
                mode_ = Mode::kStepping;
                left_ = std::max(1L, n);
            }
            else if(cmd == "continue")
                mode_ = Mode::kRunning;
            else if(cmd == "stop")
                mode_ = Mode::kRunning;
            else if(cmd != "status")
                return R"({"error": "unknown command"})";
        }
        if(cmd == "stop" && stop_)
            stop_();
        wake_.notify_all();
        std::lock_guard lock(mutex_);
        return State();
    }

    void RunControl::Serve()
    {
        while(!quit_)
        {
            pollfd p{listen_fd_, POLLIN, 0};
            if(::poll(&p, 1, 200) <= 0)
                continue;
            const int fd = ::accept(listen_fd_, nullptr, nullptr);
            if(fd < 0)
                continue;
            std::string line;
            char        c = 0;
            pollfd      q{fd, POLLIN, 0};
            while(line.size() < 256 && ::poll(&q, 1, 1000) > 0 && ::read(fd, &c, 1) == 1 && c != '\n')
                line += c;
            const std::string reply = Command(line) + "\n";
            [[maybe_unused]] const auto written = ::write(fd, reply.data(), reply.size());
            ::close(fd);
        }
    }
}
