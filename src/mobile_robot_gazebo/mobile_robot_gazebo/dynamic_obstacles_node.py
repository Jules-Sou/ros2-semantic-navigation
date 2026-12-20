#!/usr/bin/env python3

"""Contrôleur reproductible des obstacles dynamiques Gazebo Classic."""

import rclpy
from rclpy.node import Node

from gazebo_msgs.srv import SetEntityState
from std_srvs.srv import Trigger


class DynamicObstaclesNode(Node):
    """Contrôle DYN-01 avec démarrage et réinitialisation explicites."""

    def __init__(self):
        super().__init__('dynamic_obstacles_node')

        # Paramètres du scénario DYN-01.
        self.declare_parameter('entity_name', 'dynamic_cylinder_01')
        self.declare_parameter('x_min', -0.5)
        self.declare_parameter('x_max', 0.5)
        self.declare_parameter('y', -4.0)
        self.declare_parameter('z', 0.5)
        self.declare_parameter('speed', 0.2)
        self.declare_parameter('update_rate', 20.0)

        self.entity_name = self.get_parameter('entity_name').value
        self.x_min = float(self.get_parameter('x_min').value)
        self.x_max = float(self.get_parameter('x_max').value)
        self.y = float(self.get_parameter('y').value)
        self.z = float(self.get_parameter('z').value)
        self.speed = float(self.get_parameter('speed').value)
        self.update_rate = float(
            self.get_parameter('update_rate').value
        )

        # Vérification des paramètres.
        if self.x_max <= self.x_min:
            raise ValueError('x_max doit être supérieur à x_min.')

        if self.speed <= 0.0:
            raise ValueError('speed doit être strictement positif.')

        if self.update_rate <= 0.0:
            raise ValueError('update_rate doit être positif.')

        # États : RESETTING, IDLE, RUNNING.
        self.state = 'RESETTING'
        self.start_time = None
        self.last_sim_time = None

        # Suivi des requêtes asynchrones Gazebo.
        self.pending_future = None
        self.pending_kind = None
        self.last_error_reported = False

        # Client de positionnement Gazebo.
        self.client = self.create_client(
            SetEntityState,
            '/gazebo/set_entity_state'
        )

        self.get_logger().info(
            'Attente du service /gazebo/set_entity_state...'
        )

        while rclpy.ok() and not self.client.wait_for_service(
            timeout_sec=1.0
        ):
            self.get_logger().info(
                'Service Gazebo indisponible.'
            )

        # Services de pilotage du scénario.
        self.start_service = self.create_service(
            Trigger,
            '/dynamic_obstacles/start',
            self.handle_start
        )

        self.reset_service = self.create_service(
            Trigger,
            '/dynamic_obstacles/reset',
            self.handle_reset
        )

        # Service de consultation de l'état.
        self.status_service = self.create_service(
            Trigger,
            '/dynamic_obstacles/status',
            self.handle_status
        )

        # Boucle de contrôle.
        self.timer = self.create_timer(
            1.0 / self.update_rate,
            self.update_obstacle
        )

        self.get_logger().info(
            f'DYN-01 initialisation : {self.entity_name}'
        )

        self.get_logger().info(
            'Services : /dynamic_obstacles/start et '
            '/dynamic_obstacles/reset'
        )

    def compute_position(self, elapsed):
        """Calcule la trajectoire triangulaire périodique."""

        distance = self.x_max - self.x_min
        travel_time = distance / self.speed
        period = 2.0 * travel_time

        phase = elapsed % period

        if phase <= travel_time:
            return self.x_min + self.speed * phase

        return self.x_max - self.speed * (
            phase - travel_time
        )

    def handle_status(self, request, response):
        """Retourne l’état courant du contrôleur."""

        response.success = True
        response.message = self.state

        return response

    def handle_start(self, request, response):
        """Autorise le démarrage uniquement depuis IDLE."""

        if self.state != 'IDLE':
            response.success = False
            response.message = (
                f'Démarrage refusé : état {self.state}.'
            )
            return response

        if self.pending_future is not None:
            response.success = False
            response.message = 'Commande Gazebo encore en cours.'
            return response

        now = self.get_clock().now().nanoseconds / 1e9

        if now <= 0.0:
            response.success = False
            response.message = 'Horloge simulée indisponible.'
            return response

        self.start_time = now
        self.last_sim_time = now
        self.state = 'RUNNING'

        response.success = True
        response.message = 'DYN-01 démarré.'

        self.get_logger().info(
            f'DYN-01 START : t0={now:.3f} s'
        )

        return response

    def handle_reset(self, request, response):
        """Demande une réinitialisation contrôlée."""

        self.state = 'RESETTING'
        self.start_time = None

        response.success = True
        response.message = (
            'Réinitialisation demandée. '
            'Attendre le retour à IDLE avant START.'
        )

        self.get_logger().info('DYN-01 RESET demandé.')

        return response

    def send_position(self, x, kind):
        """Envoie une seule requête asynchrone à Gazebo."""

        request = SetEntityState.Request()

        request.state.name = self.entity_name
        request.state.reference_frame = 'world'

        request.state.pose.position.x = float(x)
        request.state.pose.position.y = self.y
        request.state.pose.position.z = self.z

        request.state.pose.orientation.w = 1.0

        # Annuler les vitesses imposées.
        request.state.twist.linear.x = 0.0
        request.state.twist.linear.y = 0.0
        request.state.twist.linear.z = 0.0

        request.state.twist.angular.x = 0.0
        request.state.twist.angular.y = 0.0
        request.state.twist.angular.z = 0.0

        self.pending_kind = kind
        self.pending_future = self.client.call_async(request)

    def process_pending(self):
        """Traite la réponse avant toute nouvelle commande."""

        if self.pending_future is None:
            return True

        if not self.pending_future.done():
            return False

        kind = self.pending_kind
        future = self.pending_future

        self.pending_future = None
        self.pending_kind = None

        try:
            result = future.result()

            if result is None or not result.success:
                raise RuntimeError(
                    'Gazebo a refusé la commande.'
                )

            self.last_error_reported = False

            # Une réponse RESET valide confirme la pose initiale.
            if kind == 'RESET' and self.state == 'RESETTING':
                self.state = 'IDLE'
                self.get_logger().info(
                    'DYN-01 réinitialisé : état IDLE.'
                )

        except Exception as exc:
            if not self.last_error_reported:
                self.get_logger().error(
                    f'Commande Gazebo échouée : {exc}'
                )
                self.last_error_reported = True

        return True

    def update_obstacle(self):
        """Pilote le mouvement selon l'état du scénario."""

        now = self.get_clock().now().nanoseconds / 1e9

        if now <= 0.0:
            return

        # Détecter un retour en arrière de l'horloge Gazebo.
        if (
            self.last_sim_time is not None
            and now < self.last_sim_time
        ):
            self.state = 'RESETTING'
            self.start_time = None

            self.get_logger().warn(
                'Horloge réinitialisée : RESET automatique.'
            )

        self.last_sim_time = now

        # Attendre la fin des commandes précédentes.
        if not self.process_pending():
            return

        # Réinitialisation prioritaire.
        if self.state == 'RESETTING':
            self.send_position(self.x_min, 'RESET')
            return

        # Attente d'une commande START.
        if self.state == 'IDLE':
            return

        # Mouvement périodique.
        if self.state == 'RUNNING':
            elapsed = max(0.0, now - self.start_time)
            x = self.compute_position(elapsed)

            self.send_position(x, 'MOVE')


def main(args=None):
    """Initialise et exécute le nœud ROS 2."""

    rclpy.init(args=args)
    node = None

    try:
        node = DynamicObstaclesNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
