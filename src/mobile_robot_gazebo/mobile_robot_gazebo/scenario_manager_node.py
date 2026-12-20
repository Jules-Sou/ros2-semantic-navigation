#!/usr/bin/env python3
"""Gestionnaire robuste des scénarios expérimentaux ROS 2."""

from pathlib import Path
from time import monotonic

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_srvs.srv import Trigger


class ScenarioManagerNode(Node):
    """Orchestre les contrôleurs et vérifie leurs états après commande."""

    def __init__(self):
        super().__init__('scenario_manager_node')
        self.declare_parameter('scenario_id', 'SCN-DYN-01')
        self.declare_parameter('config_file', '')
        self.declare_parameter('command_timeout_sec', 5.0)
        self.declare_parameter('status_timeout_sec', 3.0)
        self.declare_parameter('confirmation_timeout_sec', 5.0)

        self.scenario_id = self.get_parameter('scenario_id').value
        config_file = self.get_parameter('config_file').value
        self.config_path = (Path(config_file) if config_file else
                            Path(get_package_share_directory('mobile_robot_gazebo')) /
                            'config' / 'scenarios.yaml')
        self.command_timeout = float(self.get_parameter('command_timeout_sec').value)
        self.status_timeout = float(self.get_parameter('status_timeout_sec').value)
        self.confirmation_timeout = float(self.get_parameter('confirmation_timeout_sec').value)
        if min(self.command_timeout, self.status_timeout,
               self.confirmation_timeout) <= 0:
            raise ValueError('Les délais doivent être strictement positifs.')

        self.scenario = self.load_scenario()
        self.controllers = []
        for config in self.scenario['controllers']:
            self.controllers.append({
                'name': config['node'],
                'start': self.create_client(Trigger, config['start_service']),
                'reset': self.create_client(Trigger, config['reset_service']),
                'status': self.create_client(Trigger, config['status_service']),
                'state': 'UNKNOWN',
                'status_future': None,
                'status_since': 0.0,
                'status_generation': 0,
            })

        self.state = 'UNKNOWN'
        self.action = None  # START, RESET ou RECOVERY
        self.futures = {}
        self.action_since = 0.0
        self.confirm_target = None
        self.confirm_since = 0.0
        self.confirm_origin = None
        self.error_latched = False
        self.recovery_incomplete = False
        self.timeout_latched = False

        self.create_service(Trigger, '/scenario_manager/start', self.handle_start)
        self.create_service(Trigger, '/scenario_manager/reset', self.handle_reset)
        self.create_service(Trigger, '/scenario_manager/status', self.handle_status)
        self.create_timer(0.2, self.update_manager)
        self.get_logger().info(
            f'Gestionnaire prêt : {self.scenario_id} '
            f'({len(self.controllers)} contrôleur(s))')

    def load_scenario(self):
        """Charger la configuration et normaliser les contrôleurs."""
        if not self.config_path.is_file():
            raise FileNotFoundError(self.config_path)
        with self.config_path.open(encoding='utf-8') as file:
            data = yaml.safe_load(file)
        if not isinstance(data, dict):
            raise ValueError('Configuration YAML invalide.')
        scenarios = data.get('scenarios', {})
        if self.scenario_id not in scenarios:
            raise ValueError(f'Scénario inconnu : {self.scenario_id}')
        scenario = scenarios[self.scenario_id]
        if not scenario.get('obstacles'):
            raise ValueError('Aucun obstacle configuré.')
        if 'controllers' in scenario:
            controllers = scenario['controllers']
        elif 'controller' in scenario:
            controllers = [scenario['controller']]
        else:
            raise ValueError('Aucun contrôleur configuré.')
        if not isinstance(controllers, list) or not controllers:
            raise ValueError('Liste des contrôleurs invalide.')
        normalized = []
        for controller in controllers:
            if not isinstance(controller, dict):
                raise ValueError('Contrôleur invalide.')
            for key in ('node', 'start_service', 'reset_service'):
                if not controller.get(key):
                    raise ValueError(f'Champ contrôleur manquant : {key}')
            item = dict(controller)
            item.setdefault('status_service', '/dynamic_obstacles/status')
            normalized.append(item)
        names = [c['node'] for c in normalized]
        if len(names) != len(set(names)):
            raise ValueError('Noms de contrôleurs dupliqués.')
        scenario['controllers'] = normalized
        self.get_logger().info(f'Configuration chargée : {self.config_path}')
        return scenario

    def _set_state(self, state):
        if state != self.state:
            self.state = state
            self.get_logger().info(f'État du scénario : {state}')

    def _invalidate_status(self):
        """Ignorer les réponses STATUS émises avant la commande courante."""
        for controller in self.controllers:
            future = controller['status_future']
            if future is not None:
                future.cancel()
            controller['status_future'] = None
            controller['status_generation'] += 1
            controller['state'] = 'UNKNOWN'

    def _dispatch(self, action):
        """Émettre les commandes sans bloquer le thread ROS."""
        key = 'start' if action == 'START' else 'reset'
        self.action = action
        self.futures = {}
        self.action_since = monotonic()
        self.confirm_target = None
        self._invalidate_status()
        for controller in self.controllers:
            if controller[key].service_is_ready():
                try:
                    self.futures[controller['name']] = controller[key].call_async(
                        Trigger.Request())
                except Exception as exc:
                    self.get_logger().error(
                        f"Commande {action} {controller['name']} : {exc}")
                    self.futures[controller['name']] = None
            else:
                self.futures[controller['name']] = None
        self._set_state('STARTING' if action == 'START' else 'RESETTING')

    def handle_start(self, request, response):
        if self.action is not None or self.confirm_target is not None:
            response.success = False
            response.message = 'Commande déjà en cours.'
        elif self.state != 'IDLE' or self.error_latched:
            response.success = False
            response.message = f'Démarrage refusé : état {self.state}.'
        elif any(not c['start'].service_is_ready() for c in self.controllers):
            response.success = False
            response.message = 'Contrôleurs START indisponibles.'
        else:
            self._dispatch('START')
            response.success = True
            response.message = 'Démarrage demandé.'
        return response

    def handle_reset(self, request, response):
        if self.action is not None or self.confirm_target is not None:
            response.success = False
            response.message = 'Commande déjà en cours.'
        elif any(not c['reset'].service_is_ready() for c in self.controllers):
            response.success = False
            response.message = 'Contrôleurs RESET indisponibles.'
        else:
            self._dispatch('RESET')
            response.success = True
            response.message = 'Réinitialisation demandée.'
        return response

    def handle_status(self, request, response):
        details = ', '.join(f"{c['name']}={c['state']}" for c in self.controllers)
        response.success = True
        response.message = f'{self.state} | {details}'
        return response

    def _begin_recovery(self, reason):
        """Réinitialiser tous les contrôleurs après un START défaillant."""
        self.get_logger().error(f'START non confirmé : {reason}. RESET de sécurité.')
        self.error_latched = True
        self.recovery_incomplete = False
        self._dispatch('RECOVERY')

    def _finish_action(self, now):
        """Examiner les réponses, y compris les délais dépassés."""
        if self.action is None:
            return
        timeout = now - self.action_since >= self.command_timeout
        if not timeout and not all(f is None or f.done()
                                   for f in self.futures.values()):
            return
        action = self.action
        errors = []
        for name, future in self.futures.items():
            if future is None:
                errors.append(f'{name}: service indisponible')
            elif not future.done():
                future.cancel()
                errors.append(f'{name}: délai dépassé')
            else:
                try:
                    result = future.result()
                    if result is None or not result.success:
                        errors.append(f'{name}: ' + (
                            result.message if result else 'réponse absente'))
                except Exception as exc:
                    errors.append(f'{name}: {exc}')
        self.action = None
        self.futures = {}
        if action == 'START' and any(
            'délai dépassé' in error for error in errors
        ):
            self.timeout_latched = True
        if errors:
            self.get_logger().error(f'{action} échoué : ' + '; '.join(errors))
            if action == 'START':
                self._begin_recovery('; '.join(errors))
                return
            self.error_latched = True
            if action == 'RECOVERY':
                self.recovery_incomplete = True
            self._set_state('ERROR')
            return
        self._invalidate_status()
        self.confirm_target = 'RUNNING' if action == 'START' else 'IDLE'
        self.confirm_origin = action
        self.confirm_since = now
        self._set_state('STARTING' if action == 'START' else 'RESETTING')

    def _poll_status(self, now):
        """Superviser les contrôleurs sans requêtes STATUS infinies."""
        for controller in self.controllers:
            client = controller['status']
            future = controller['status_future']
            if not client.service_is_ready():
                if future is not None:
                    future.cancel()
                controller['status_future'] = None
                controller['state'] = 'UNKNOWN'
                continue
            if future is not None:
                if future.done():
                    controller['status_future'] = None
                    try:
                        result = future.result()
                        if result is None or not result.success:
                            raise RuntimeError('Réponse STATUS invalide.')
                        if result.message not in ('IDLE', 'RUNNING', 'RESETTING'):
                            raise ValueError(f'État inconnu : {result.message}')
                        controller['state'] = result.message
                    except Exception as exc:
                        controller['state'] = 'ERROR'
                        self.get_logger().error(
                            f"Supervision {controller['name']} : {exc}")
                elif now - controller['status_since'] >= self.status_timeout:
                    future.cancel()
                    controller['status_future'] = None
                    controller['state'] = 'UNKNOWN'
                    self.get_logger().warning(
                        f"Timeout STATUS : {controller['name']}")
            if controller['status_future'] is None:
                try:
                    controller['status_future'] = client.call_async(Trigger.Request())
                    controller['status_since'] = now
                except Exception as exc:
                    controller['state'] = 'ERROR'
                    self.get_logger().error(
                        f"Requête STATUS {controller['name']} : {exc}")

    def update_manager(self):
        now = monotonic()
        self._finish_action(now)
        self._poll_status(now)
        if self.action is not None:
            return
        states = [c['state'] for c in self.controllers]
        if self.confirm_target is not None:
            if all(s == self.confirm_target for s in states):
                target = self.confirm_target
                self.confirm_target = None
                if target == 'IDLE':
                    self.error_latched = False
                    self.recovery_incomplete = False

                    if self.confirm_origin == 'RESET':
                        self.timeout_latched = False

                self.confirm_origin = None

                if self.timeout_latched:
                    self.error_latched = True
                    self._set_state('ERROR')
                else:
                    self._set_state(target)
            elif now - self.confirm_since >= self.confirmation_timeout:
                target = self.confirm_target
                self.confirm_target = None
                if target == 'RUNNING':
                    self._begin_recovery('confirmation RUNNING expirée')
                else:
                    self.error_latched = True
                    self.recovery_incomplete = True
                    self.get_logger().error('RESET non confirmé : état physique incertain.')
                    self._set_state('ERROR')
            return
        if self.error_latched:
            self._set_state('ERROR')
        elif 'ERROR' in states:
            self._set_state('ERROR')
        elif 'UNKNOWN' in states:
            self._set_state('UNKNOWN')
        elif all(s == 'IDLE' for s in states):
            self._set_state('IDLE')
        elif all(s == 'RUNNING' for s in states):
            self._set_state('RUNNING')
        else:
            self._set_state('MIXED')


def main(args=None):
    rclpy.init(args=args)
    node = ScenarioManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
