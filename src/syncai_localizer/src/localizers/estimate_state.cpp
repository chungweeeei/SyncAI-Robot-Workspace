#include "syncai_localizer/localizers/estimate_state.h"

EstimateState::EstimateState(std::uint64_t first_epoch)
{
  m_state.epoch = first_epoch;
}

void EstimateState::queue(const Eigen::Matrix4f & pose, GuessOwner owner)
{
  std::lock_guard<std::mutex> lock(m_mutex);
  m_state.pending = PendingGuess{pose, owner};
  m_state.converged = false;
  ++m_state.epoch;
  m_last_queued = pose;
}

bool EstimateState::withdraw(const Eigen::Matrix4f & pose)
{
  std::lock_guard<std::mutex> lock(m_mutex);
  if (!m_state.pending || m_state.pending->pose != pose) return false;
  m_state.pending.reset();
  return true;
}

bool EstimateState::accept(const std::optional<Eigen::Matrix4f> & round_guess)
{
  std::lock_guard<std::mutex> lock(m_mutex);
  if (m_state.converged || !m_state.pending) return false;
  if (!round_guess || m_state.pending->pose != *round_guess) return false;
  m_state.pending.reset();
  m_state.converged = true;
  m_state.established = true;
  return true;
}

void EstimateState::onMapLoaded(const std::string & name)
{
  std::lock_guard<std::mutex> lock(m_mutex);
  m_state.map = name;
  m_state.established = false;
  ++m_state.epoch;
}

bool EstimateState::isLatestGuess(const Eigen::Matrix4f & pose) const
{
  std::lock_guard<std::mutex> lock(m_mutex);
  return m_last_queued == pose;
}

EstimateState::Snapshot EstimateState::snapshot() const
{
  std::lock_guard<std::mutex> lock(m_mutex);
  return m_state;
}
