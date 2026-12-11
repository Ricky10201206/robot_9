#ifndef MATRIX_CHECKER_H
#define MATRIX_CHECKER_H

#include <vector>
#include <atomic>
#include <thread>
#include <mutex>
#include <functional>

class MatrixChecker {
  private:
    std::vector<std::vector<double>> previous_matrix_;

    std::mutex matrix_mutex_;

    std::atomic<bool> running_;

    std::thread checker_thread_;

    std::function<std::vector<std::vector<double>>()> get_matrix_func_;

    void checkerLoop();

  public:
    MatrixChecker(std::function<std::vector<std::vector<double>>()> get_matrix_func);

    ~MatrixChecker();

    bool isUpdated(const std::vector<std::vector<double>>& current_matrix);

    void start();
    
    void stop();
};

#endif