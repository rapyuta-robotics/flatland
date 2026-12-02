#ifndef FLATLAND_SERVER_MESSAGE_SERVER_H
#define FLATLAND_SERVER_MESSAGE_SERVER_H

#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace flatland_server
{

template <class T>
class Subscriber;
template <class T>
class Publisher;
class MessageServer;
class MessageTopicBase
{
};

template <class T>
class MessageTopic : public MessageTopicBase
{
public:
  std::vector<Subscriber<T>> subscribers_;
};

template <class T>
class Subscriber
{
public:
  Subscriber() = default;

  explicit Subscriber(
    MessageTopic<T> * topic, const std::function<void(const T &)> & callback_function)
  : topic_(topic), callback_function_(callback_function)
  {
  }

private:
  MessageTopic<T> * topic_;
  std::function<void(const T &)> callback_function_;

  friend class Publisher<T>;
};

template <class T>
class Publisher
{
public:
  Publisher() = default;
  explicit Publisher(MessageTopic<T> * topic) : topic_(topic) {}

  void publish(const T &);

private:
  MessageTopic<T> * topic_;
};

/**
 * In-process topics for plugins of one world. Callbacks run synchronously in
 * the thread that calls publish(). Not thread safe.
 */
class MessageServer
{
private:
  std::unordered_map<std::string, std::unique_ptr<MessageTopicBase>> topics_;

  template <class T>
  MessageTopic<T> * get_message_topic(const std::string & name);

public:
  template <class T>
  Subscriber<T> subscribe(
    const std::string & name, const std::function<void(const T &)> & callback_function);

  template <class T>
  Publisher<T> advertise(const std::string & name);
};

template <class T>
MessageTopic<T> * MessageServer::get_message_topic(const std::string & name)
{
  auto msg_topic = topics_.find(name);
  if (msg_topic == topics_.end()) {
    msg_topic = topics_.emplace(name, std::unique_ptr<MessageTopic<T>>(new MessageTopic<T>())).first;
  }
  return static_cast<MessageTopic<T> *>((msg_topic->second).get());
}

template <class T>
Subscriber<T> MessageServer::subscribe(
  const std::string & name, const std::function<void(const T &)> & callback_function)
{
  MessageTopic<T> * topic = get_message_topic<T>(name);

  // TODO - a subscriber is never removed from the topic list
  topic->subscribers_.emplace_back(topic, callback_function);
  return topic->subscribers_.back();
}

template <class T>
Publisher<T> MessageServer::advertise(const std::string & name)
{
  MessageTopic<T> * topic = get_message_topic<T>(name);
  return Publisher<T>(topic);
}

template <class T>
void Publisher<T>::publish(const T & t)
{
  for (const Subscriber<T> & subscriber : topic_->subscribers_) {
    subscriber.callback_function_(t);
  }
}
}  // namespace flatland_server

#endif  // FLATLAND_SERVER_MESSAGE_SERVER_H
