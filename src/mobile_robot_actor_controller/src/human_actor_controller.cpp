#include <atomic>
#include <cmath>
#include <chrono>
#include <functional>
#include <memory>
#include <thread>

#include <boost/shared_ptr.hpp>

#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/Actor.hh>
#include <gazebo/physics/physics.hh>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace gazebo
{

class HumanActorController : public ModelPlugin
{
public:
  enum class State
  {
    IDLE,
    RUNNING,
    RESETTING
  };

  // Initialiser le contrôleur et les services ROS 2.
  void Load(physics::ModelPtr model, sdf::ElementPtr) override
  {
    actor_ = boost::dynamic_pointer_cast<physics::Actor>(model);

    if (!actor_)
    {
      gzerr << "[DYN-02] Le modèle n'est pas un acteur.\n";
      return;
    }

    // Récupérer le proxy physique associé à DYN-02.
    collision_proxy_ = actor_->GetWorld()->ModelByName(
      "human_collision_proxy");

    if (!collision_proxy_)
    {
      gzerr << "[DYN-02] Proxy physique introuvable.\n";
      return;
    }

    if (!rclcpp::ok())
    {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }

    node_ = std::make_shared<rclcpp::Node>(
      "human_actor_controller");

    using Trigger = std_srvs::srv::Trigger;
    using std::placeholders::_1;
    using std::placeholders::_2;

    start_service_ = node_->create_service<Trigger>(
      "/human_actor/start",
      std::bind(
        &HumanActorController::Start,
        this, _1, _2));

    reset_service_ = node_->create_service<Trigger>(
      "/human_actor/reset",
      std::bind(
        &HumanActorController::ResetActor,
        this, _1, _2));

    status_service_ = node_->create_service<Trigger>(
      "/human_actor/status",
      std::bind(
        &HumanActorController::Status,
        this, _1, _2));

    // Exécuter les callbacks ROS séparément de Gazebo.
    executor_.add_node(node_);

    ros_thread_ = std::thread([this]() {
      executor_.spin();
    });

    // Modifier l'acteur uniquement dans le thread Gazebo.
    update_connection_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&HumanActorController::OnUpdate, this));

    state_.store(State::RESETTING);

    RCLCPP_INFO(
      node_->get_logger(),
      "DYN-02 chargé : %s",
      actor_->GetName().c_str());
  }

  // Arrêter proprement le thread ROS.
  ~HumanActorController() override
  {
    update_connection_.reset();
    executor_.cancel();

    if (ros_thread_.joinable())
    {
      ros_thread_.join();
    }

    if (node_)
    {
      executor_.remove_node(node_);
    }
  }

private:
  using Trigger = std_srvs::srv::Trigger;
  using Request = std::shared_ptr<Trigger::Request>;
  using Response = std::shared_ptr<Trigger::Response>;

  // Demander le démarrage de l'acteur.
  void Start(const Request, Response response)
  {
    State expected = State::IDLE;

    if (state_.compare_exchange_strong(
          expected, State::RUNNING))
    {
      response->success = true;
      response->message = "Démarrage demandé.";
    }
    else
    {
      response->success = false;
      response->message = "Acteur non disponible en état IDLE.";
    }
  }

  // Demander une réinitialisation.
  void ResetActor(const Request, Response response)
  {
    state_.store(State::RESETTING);

    response->success = true;
    response->message = "Réinitialisation demandée.";
  }

  // Retourner l'état courant.
  void Status(const Request, Response response)
  {
    response->success = true;

    switch (state_.load())
    {
      case State::IDLE:
        response->message = "IDLE";
        break;

      case State::RUNNING:
        response->message = "RUNNING";
        break;

      case State::RESETTING:
        response->message = "RESETTING";
        break;
    }
  }

  // Piloter l'animation avec le temps simulé.
  void OnUpdate()
  {
    if (!actor_)
    {
      return;
    }

    const double now =
      actor_->GetWorld()->SimTime().Double();

    const State state = state_.load();

    // Synchroniser le proxy physique avec l'acteur animé.
    if (collision_proxy_)
    {
      const auto actor_pose = actor_->WorldPose();

      ignition::math::Pose3d proxy_pose = actor_pose;

      // Centrer le cylindre à 0,9 m au-dessus du sol.
      proxy_pose.Pos().Z() = 0.9;

      // Garder le cylindre vertical.
      proxy_pose.Rot() = ignition::math::Quaterniond::Identity;

      collision_proxy_->SetWorldPose(proxy_pose);
    }

    if (state == State::RESETTING)
    {
      // Arrêter puis réinitialiser l'acteur.
      actor_->Stop();
      actor_->Reset();
      actor_->SetScriptTime(0.0);

      elapsed_ = 0.0;
      last_time_ = now;

      state_.store(State::IDLE);
      return;
    }

    if (state == State::IDLE)
    {
      last_time_ = now;
      return;
    }

    // Éviter les sauts après une pause ou un reset temporel.
    double dt = now - last_time_;

    if (dt < 0.0)
    {
      dt = 0.0;
    }

    last_time_ = now;
    elapsed_ += dt;

    // La trajectoire SDF dure 10 secondes.
    const double script_time =
      std::fmod(elapsed_, 10.0);

    // Activer le script si nécessaire.
    if (!actor_->IsActive())
    {
      actor_->Play();
    }

    // Laisser Gazebo actualiser normalement l'animation.
    // Le temps du script est piloté par Gazebo.
    (void)script_time;
  }

  physics::ActorPtr actor_;
  physics::ModelPtr collision_proxy_;
  event::ConnectionPtr update_connection_;

  rclcpp::Node::SharedPtr node_;

  rclcpp::Service<Trigger>::SharedPtr start_service_;
  rclcpp::Service<Trigger>::SharedPtr reset_service_;
  rclcpp::Service<Trigger>::SharedPtr status_service_;

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread ros_thread_;

  std::atomic<State> state_{State::RESETTING};

  double elapsed_{0.0};
  double last_time_{0.0};
};

GZ_REGISTER_MODEL_PLUGIN(HumanActorController)

}  // namespace gazebo
