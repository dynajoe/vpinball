// PROBE (not for cab-release): what happened since the last frame, printed when a frame is late
#pragma once
#include <mutex>
#include <string>
#include <vector>
#include <cstdio>
namespace ProbeEvents
{
inline std::mutex s_mutex;
inline std::vector<std::string> s_events;
inline void Add(std::string e)
{
   const std::lock_guard lock(s_mutex);
   if (s_events.size() < 60)
      s_events.push_back(std::move(e));
}
inline void EndFrame(const double frameMs, const double flipMs, const double submitMs, const double limitMs)
{
   const std::lock_guard lock(s_mutex);
   if (frameMs > limitMs)
   {
      fprintf(stderr, "LATEFRAME: %.1f ms | flip %.1f (bgfx submit %.1f) | %d events", frameMs, flipMs, submitMs, static_cast<int>(s_events.size()));
      for (const auto& e : s_events)
         fprintf(stderr, " ; %s", e.c_str());
      fprintf(stderr, "\n");
   }
   s_events.clear();
}
}
