#ifndef FLATLAND_SERVER_MESSAGE_SERVER_H
#define FLATLAND_SERVER_MESSAGE_SERVER_H

#include <algorithm>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <typeindex>
#include <typeinfo>
#include <unordered_map>
#include <utility>
#include <vector>

namespace flatland_server
{

class MessageServer;
class MessageTopicBase
{
public:
  explicit MessageTopicBase(std::type_index type) : type_(type) {}
  virtual ~MessageTopicBase() = default;

  const std::type_index type_;  ///< message type of the topic
};

template <class T>
class MessageTopic : public MessageTopicBase
{
public:
  MessageTopic() : MessageTopicBase(typeid(T)) {}

  using Callback = std::function<void(const T &)>;
  std::vector<std::weak_ptr<const Callback>> subscribers_;
};

/**
 * Handle of a subscription. The subscription ends when the handle and all its
 * copies are destroyed, so keep it as long as the callback may run.
 */
template <class T>
class Subscriber
{
public:
  Subscriber() = default;

private:
  explicit Subscriber(std::shared_ptr<const typename MessageTopic<T>::Callback> callback)
  : callback_(std::move(callback))
  {
  }

  std::shared_ptr<const typename MessageTopic<T>::Callback> callback_;

  friend class MessageServer;
};

template <class T>
class Publisher
{
public:
  Publisher() = default;
  explicit Publisher(std::shared_ptr<MessageTopic<T>> topic) : topic_(std::move(topic)) {}

  void publish(const T &);

private:
  std::shared_ptr<MessageTopic<T>> topic_;
};

/**
 * In-process topics for plugins of one world. Callbacks run synchronously in
 * the thread that calls publish(). Not thread safe.
 */
class MessageServer
{
private:
  std::unordered_map<std::string, std::shared_ptr<MessageTopicBase>> topics_;

  template <class T>
  std::shared_ptr<MessageTopic<T>> get_message_topic(const std::string & name);

public:
  template <class T>
  [[nodiscard]] Subscriber<T> subscribe(
    const std::string & name, const std::function<void(const T &)> & callback_function);

  template <class T>
  Publisher<T> advertise(const std::string & name);
};

template <class T>
std::shared_ptr<MessageTopic<T>> MessageServer::get_message_topic(const std::string & name)
{
  auto msg_topic = topics_.find(name);
  if (msg_topic == topics_.end()) {
    msg_topic = topics_.emplace(name, std::make_shared<MessageTopic<T>>()).first;
  } else if (msg_topic->second->type_ != std::type_index(typeid(T))) {
    throw std::invalid_argument("MessageServer: topic \"" + name + "\" has another message type");
  }
  return std::static_pointer_cast<MessageTopic<T>>(msg_topic->second);
}

template <class T>
Subscriber<T> MessageServer::subscribe(
  const std::string & name, const std::function<void(const T &)> & callback_function)
{
  auto topic = get_message_topic<T>(name);
  auto & subscribers = topic->subscribers_;
  subscribers.erase(
    std::remove_if(
      subscribers.begin(), subscribers.end(),
      [](const std::weak_ptr<const typename MessageTopic<T>::Callback> & s) { return s.expired(); }),
    subscribers.end());

  auto callback = std::make_shared<const typename MessageTopic<T>::Callback>(callback_function);
  subscribers.push_back(callback);
  return Subscriber<T>(callback);
}

template <class T>
Publisher<T> MessageServer::advertise(const std::string & name)
{
  return Publisher<T>(get_message_topic<T>(name));
}

template <class T>
void Publisher<T>::publish(const T & t)
{
  if (!topic_) {
    throw std::logic_error("MessageServer: publish() on a Publisher that advertise() did not make");
  }
  // a copy: a callback may subscribe, or drop a subscriber, on this topic
  const auto subscribers = topic_->subscribers_;
  for (const auto & subscriber : subscribers) {
    if (auto callback = subscriber.lock()) {
      (*callback)(t);
    }
  }
}
}  // namespace flatland_server

#endif  // FLATLAND_SERVER_MESSAGE_SERVER_H
