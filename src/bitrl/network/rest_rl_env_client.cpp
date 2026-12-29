#include "bitrl/network/rest_rl_env_client.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/extern/HTTPRequest.hpp"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>

namespace bitrl
{
namespace network
{

namespace
{

/// \brief Maximum number of response body characters shown in error messages
constexpr std::size_t MAX_ERROR_BODY_CHARS = 512;

std::string body_excerpt(const std::vector<std::uint8_t> &body)
{
    auto excerpt = std::string(body.begin(), body.end());
    if (excerpt.size() > MAX_ERROR_BODY_CHARS)
    {
        excerpt.resize(MAX_ERROR_BODY_CHARS);
        excerpt += "...";
    }
    return excerpt;
}

} // namespace

RESTRLEnvClient::RESTRLEnvClient(const std::string &url, const bool initialize)
    : url_(url), is_init_(false), envs_()
{
    if (initialize)
    {
        init_();
    }
}

void RESTRLEnvClient::init_()
{

    envs_["FrozenLake"] = "/gymnasium/frozen-lake-env";
    envs_["Taxi"] = "/gymnasium/taxi-env";
    envs_["CliffWalking"] = "/gymnasium/cliff-walking-env";
    envs_["BlackJack"] = "/gymnasium/black-jack-env";
    envs_["MountainCar"] = "/gymnasium/mountain-car-env";
    envs_["CartPole"] = "/gymnasium/cart-pole-env";
    envs_["Acrobot"] = "/gymnasium/acrobot-env";
    envs_["Pendulum"] = "/gymnasium/pendulum-env";
    envs_["GymWalk"] = "/gdrl/gym-walk-env";
}

bool RESTRLEnvClient::is_env_registered(const std::string &env_name) const noexcept
{
    auto env_itr = envs_.find(env_name);
    if (env_itr != envs_.end())
    {
        return true;
    }
    return false;
}

void RESTRLEnvClient::register_new(const std::string &name, const std::string &uri)
{

    auto env_itr = envs_.find(name);
    if (env_itr == envs_.end())
    {
        envs_[name] = uri;
        return;
    }

    throw std::logic_error("Environment: " + name + " already exists");
}

void RESTRLEnvClient::register_if_not(const std::string &name, const std::string &uri)
{

    try
    {
        register_new(name, uri);
    }
    catch (const std::logic_error &e)
    {
    }
}

std::string RESTRLEnvClient::get_uri(const std::string &name) const noexcept
{

    auto env_itr = envs_.find(name);
    if (env_itr == envs_.end())
    {
        return bitsim::consts::INVALID_STR;
    }

    return env_itr->second;
}

std::string RESTRLEnvClient::get_env_url(const std::string &name) const noexcept
{

    auto uri_ = get_uri(name);
    if (uri_ == bitsim::consts::INVALID_STR)
    {
        return bitsim::consts::INVALID_STR;
    }

    return get_url() + uri_;
}

http::Response RESTRLEnvClient::send_request(const std::string &method, const std::string &url,
                                             const std::string &body,
                                             const http::HeaderFields &headers)
{
    http::Request request{url};
    try
    {
        return request.send(method, body, headers);
    }
    catch (const std::exception &error)
    {
        throw std::runtime_error("RESTRLEnvClient: " + method + " " + url +
                                 " failed: " + error.what());
    }
}

bool RESTRLEnvClient::has_status(const http::Response &response, uint16_t expected_status) noexcept
{
    return response.status.code == expected_status;
}

void RESTRLEnvClient::check_status(const http::Response &response, uint16_t expected_status,
                                   const std::string &method, const std::string &url)
{
    if (has_status(response, expected_status))
    {
        return;
    }

    auto message = "RESTRLEnvClient: " + method + " " + url + " returned status code " +
                   std::to_string(response.status.code);
    if (!response.status.reason.empty())
    {
        message += " (" + response.status.reason + ")";
    }
    message += ", expected " + std::to_string(expected_status);

    const auto excerpt = body_excerpt(response.body);
    if (!excerpt.empty())
    {
        message += ". Response body: " + excerpt;
    }

    throw std::runtime_error(message);
}

nlohmann::json RESTRLEnvClient::request_json(const std::string &method, const std::string &url,
                                             const std::string &body,
                                             const http::HeaderFields &headers,
                                             uint16_t expected_status)
{
    const auto response = send_request(method, url, body, headers);
    check_status(response, expected_status, method, url);

    try
    {
        return nlohmann::json::parse(response.body.begin(), response.body.end());
    }
    catch (const nlohmann::json::exception &error)
    {
        throw std::runtime_error("RESTRLEnvClient: " + method + " " + url +
                                 " returned a body that is not valid JSON: " + error.what() +
                                 ". Response body: " + body_excerpt(response.body));
    }
}

nlohmann::json RESTRLEnvClient::is_alive(const std::string &env_name, const std::string &idx) const
{

    // find the source
    auto url_ = get_env_url(env_name);

    if (url_ == bitsim::consts::INVALID_STR)
    {
        throw std::logic_error("Environment: " + env_name + " is not registered");
    }

    return request_json("GET", url_ + "/" + idx + "/is-alive");
}

nlohmann::json RESTRLEnvClient::close(const std::string &env_name, const std::string &idx) const
{

    // find the source
    auto url_ = get_env_url(env_name);

    if (url_ == bitsim::consts::INVALID_STR)
    {
        throw std::logic_error("Environment: " + env_name + " is not registered");
    }

    return request_json("POST", url_ + "/" + idx + "/close", "",
                        {{"Content-Type", "application/json"}}, 202);
}

nlohmann::json RESTRLEnvClient::n_copies(const std::string &env_name,
                                         const std::string & /*version*/) const
{
    auto url_ = get_env_url(env_name);

    if (url_ == bitsim::consts::INVALID_STR)
    {
        throw std::logic_error("Environment: " + env_name + " is not registered");
    }

    return request_json("GET", url_ + "/copies");
}

nlohmann::json RESTRLEnvClient::reset(const std::string &env_name, const std::string &idx,
                                      const uint_t seed, const nlohmann::json &options) const
{

    // find the source
    auto url_ = get_env_url(env_name);

    if (url_ == bitsim::consts::INVALID_STR)
    {
        throw std::logic_error("Environment: " + env_name + " is not registered");
    }

    const auto request_url = url_ + "/" + idx + "/reset";

    nlohmann::json request_body;
    request_body["seed"] = seed;
    request_body["options"] = options;

    std::cout << "Sending body request: " << request_body.dump() << std::endl;
    return request_json("POST", request_url, request_body.dump(),
                        {{"Content-Type", "application/json"}}, 202);
}

nlohmann::json RESTRLEnvClient::make(const std::string &env_name, const std::string &version,
                                     const nlohmann::json &options) const
{

    // find the source
    auto url_ = get_env_url(env_name);

    if (url_ == bitsim::consts::INVALID_STR)
    {
        throw std::logic_error("Environment: " + env_name + " is not registered");
    }

    const auto request_url = url_ + "/make";

    nlohmann::json request_body;
    request_body["version"] = version;
    request_body["options"] = options;

    std::cout << "Sending body request: " << request_body.dump() << std::endl;

    return request_json("POST", request_url, request_body.dump(),
                        {{"Content-Type", "application/json"}}, 201);
}

nlohmann::json RESTRLEnvClient::dynamics(const std::string &env_name, const std::string &idx,
                                         const uint_t sidx, const uint_t aidx) const
{

    // find the source
    auto url_ = get_env_url(env_name);

    if (url_ == bitsim::consts::INVALID_STR)
    {
        throw std::logic_error("Environment: " + env_name + " is not registered");
    }

    auto request_url = url_ + "/" + idx + "/dynamics?state_id=" + std::to_string(sidx);
    if (aidx != consts::INVALID_ID)
    {
        request_url += "&action_id=" + std::to_string(aidx);
    }

    return request_json("GET", request_url);
}

bool RESTRLEnvClient::has_gymnasium() const
{

    const auto request_url = url_ + "/api-info/gymnasium";
    const auto response = send_request("GET", request_url);
    return has_status(response, 200);
}

std::vector<std::string> RESTRLEnvClient::gymnasium_envs() const
{

    const auto request_url = url_ + "/api-info/gymnasium/envs";
    auto j = request_json("GET", request_url);
    return j["envs"];
}

} // namespace network
} // namespace bitrl
