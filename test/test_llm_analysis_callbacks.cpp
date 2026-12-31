#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <unistd.h>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <fabric_generator_prompttools/prompttools_llm_analysis.hpp>

using namespace std::chrono_literals;

TEST(PromptToolsLlmAnalysis, ResponsesCompleteInsideDefaultGroupServiceCallback)
{
  rclcpp::init(0, nullptr);
  const std::string prefix = "/prompttools_callback_test_" + std::to_string(getpid());
  auto stub_node = std::make_shared<rclcpp::Node>("prompttools_callback_stubs");
  std::atomic<int> prompt_calls{0};
  std::atomic<int> embedding_calls{0};
  std::atomic<int> tokenization_calls{0};

  auto prompt_service = stub_node->create_service<prompt_msgs::srv::Prompt>(
      prefix + "/prompt", [&prompt_calls](const std::shared_ptr<prompt_msgs::srv::Prompt::Request>,
                       std::shared_ptr<prompt_msgs::srv::Prompt::Response> response) {
        ++prompt_calls;
        response->response.success = true;
        response->response.response = "local response";
      });
  auto embedding_service = stub_node->create_service<prompt_msgs::srv::Embedding>(
      prefix + "/embedding", [&embedding_calls](const std::shared_ptr<prompt_msgs::srv::Embedding::Request>,
                           std::shared_ptr<prompt_msgs::srv::Embedding::Response> response) {
        ++embedding_calls;
        prompt_msgs::msg::Embedding embedding;
        embedding.is_float = true;
        embedding.float_embedding = {0.25f, 0.75f};
        response->output.embeddings.push_back(embedding);
      });
  auto tokenization_service = stub_node->create_service<prompt_msgs::srv::Tokenize>(
      prefix + "/tokenize", [&tokenization_calls](const std::shared_ptr<prompt_msgs::srv::Tokenize::Request>,
                            std::shared_ptr<prompt_msgs::srv::Tokenize::Response> response) {
        ++tokenization_calls;
        response->output.success = true;
        response->output.tokens = {4, 2};
      });

  auto options = rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("PromptToolsLlmAnalysis.services.prompt", prefix + "/prompt"),
      rclcpp::Parameter("PromptToolsLlmAnalysis.services.embedding", prefix + "/embedding"),
      rclcpp::Parameter("PromptToolsLlmAnalysis.services.tokenize", prefix + "/tokenize"),
      rclcpp::Parameter("PromptToolsLlmAnalysis.service_wait_timeout_sec", 5),
      rclcpp::Parameter("PromptToolsLlmAnalysis.request_timeout_sec", 1),
  });
  auto node = std::make_shared<rclcpp::Node>("prompttools_callback_caller", options);
  fabric::PromptToolsLlmAnalysis analysis;
  analysis.initialize(node);
  auto outer_service = node->create_service<prompt_msgs::srv::Prompt>(
      prefix + "/outer", [&analysis](const std::shared_ptr<prompt_msgs::srv::Prompt::Request>,
                     std::shared_ptr<prompt_msgs::srv::Prompt::Response> response) {
        fabric::LlmPromptRequest prompt;
        prompt.user_prompt = "test";
        const auto prompt_result = analysis.prompt(prompt);
        fabric::LlmEmbeddingRequest embedding;
        embedding.text = "test";
        const auto embedding_result = analysis.embed(embedding);
        fabric::LlmTokenizationRequest tokenization;
        tokenization.text = "test";
        const auto tokenization_result = analysis.tokenize(tokenization);
        response->response.success = prompt_result.success && prompt_result.response == "local response" &&
                                     embedding_result.success && embedding_result.embedding.size() == 2 &&
                                     tokenization_result.success && tokenization_result.tokens.size() == 2;
      });
  auto client = stub_node->create_client<prompt_msgs::srv::Prompt>(prefix + "/outer");
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(stub_node);
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  const bool service_ready = client->wait_for_service(5s);
  EXPECT_TRUE(service_ready);
  if (service_ready)
  {
    auto future = client->async_send_request(std::make_shared<prompt_msgs::srv::Prompt::Request>());
    const auto status = future.wait_for(5s);
    EXPECT_EQ(status, std::future_status::ready);
    if (status == std::future_status::ready)
    {
      EXPECT_TRUE(future.get()->response.success);
    }
  }
  EXPECT_EQ(prompt_calls.load(), 1);
  EXPECT_EQ(embedding_calls.load(), 1);
  EXPECT_EQ(tokenization_calls.load(), 1);
  analysis.shutdown();
  executor.cancel();
  spin_thread.join();
  rclcpp::shutdown();
}