#include "matrix_checker.h"
#include <iostream>
#include <chrono>

MatrixChecker::MatrixChecker(std::function<std::vector<std::vector<double>>()> get_matrix_func)
    : running_(false), get_matrix_func_(get_matrix_func) 
{
  previous_matrix_ = std::vector<std::vector<double>>(4, std::vector<double>(4, 0.0));
}

MatrixChecker::~MatrixChecker() 
{
  stop();
}

bool MatrixChecker::isUpdated(const std::vector<std::vector<double>>& current_matrix) 
{
  std::lock_guard<std::mutex> lock(matrix_mutex_);
  if (current_matrix.size() != 4 || current_matrix[0].size() != 4) 
  {
    return false;
  }

  bool updated = false;
  for (size_t i = 0; i < 4; ++i) 
  {
    for (size_t j = 0; j < 4; ++j) 
    {
      if (previous_matrix_[i][j] != current_matrix[i][j]) 
      {
        updated = true;
        previous_matrix_[i][j] = current_matrix[i][j];
      }
    }
  }
  return updated;
}

void MatrixChecker::start() 
{
  if (running_) return;
  running_ = true;
  checker_thread_ = std::thread(&MatrixChecker::checkerLoop, this);
}

void MatrixChecker::stop() 
{
  if (!running_) return;
  running_ = false;
  if (checker_thread_.joinable()) checker_thread_.join();
}

void MatrixChecker::checkerLoop() 
{
  while (running_) 
  {
    auto current_matrix = get_matrix_func_();
    bool updated = isUpdated(current_matrix);
    if (updated) 
    {
      std::cout << "Matrix updated!" << std::endl;
      // 这里可以添加更新标志的处理，比如设置一个标志或回调
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 调整间隔
  }
}