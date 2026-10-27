# payload_capability.py - decides whether THIS fleet bids for a delivery (2026-10-06).
#
# RMF task capabilities are per FLEET (rmf_fleet.task_capabilities), so "only limo2
# can pick/place" is expressed by limo2 having its own fleet. This module adds the
# finer check: which payloads that fleet's mechanism can actually move.
#
# RMF calls check() for the pickup and for the dropoff of every delivery request
# BEFORE the fleet bids (FleetUpdateHandle::consider_delivery_requests). Rejecting
# here means "this fleet does not bid"; if no fleet accepts, the dispatcher rejects
# the task and the reasons appear on /task_api_responses.
#
# The RMF payload format has no weight field (sku, quantity, compartment only), so
# weight comes from sku_catalogue (kg per unit) in the fleet config.
#
# Config (fleet yaml, top level - the C++ config parser ignores these keys):
#   payload_capability:
#     mechanism: screw_jack
#     accepted_skus: [pallet]      # empty/missing = any sku in sku_catalogue
#     accepted_handlers: []        # empty/missing = any handler
#     max_items: 1                 # total quantity per pickup/dropoff
#     max_load_kg: 2.0
#   sku_catalogue:
#     pallet: 0.5                  # kg per unit
#
# J2 (2026-10-07): with require_jack_down: true the PICKUP check also needs at least one
# jack robot whose jack_server reports '0' (DOWN). A jack that is UP, UNKNOWN, MOVING or
# OFFLINE (or a server not heard from) means: do not bid - a load must start from DOWN.

import rmf_adapter


class PayloadCapability:
    def __init__(self, config_yaml, fleet_name, jack_state_fn=None, jack_robots=()):
        cap = config_yaml.get('payload_capability', {}) or {}
        self.fleet_name = fleet_name
        self.jack_state_fn = jack_state_fn            # J2: RobotAPI.jack_state
        self.jack_robots = list(jack_robots)
        self.require_jack_down = bool(cap.get('require_jack_down', False))
        self.mechanism = cap.get('mechanism', 'none')
        self.accepted_skus = set(cap.get('accepted_skus', []) or [])
        self.accepted_handlers = set(cap.get('accepted_handlers', []) or [])
        self.max_items = int(cap.get('max_items', 1))
        self.max_load_kg = float(cap.get('max_load_kg', 0.0))
        self.catalogue = {
            str(k): float(v)
            for k, v in (config_yaml.get('sku_catalogue', {}) or {}).items()}

    def summary(self):
        return (f"mechanism={self.mechanism} skus={sorted(self.accepted_skus) or 'any'} "
                f"handlers={sorted(self.accepted_handlers) or 'any'} "
                f"max_items={self.max_items} max_load_kg={self.max_load_kg} "
                f"require_jack_down={self.require_jack_down} jack_robots={self.jack_robots}")

    def jack_errors(self, prefix):
        """J2: [] if some jack robot is DOWN ('0'), else why not."""
        if not self.require_jack_down:
            return []
        if self.jack_state_fn is None or not self.jack_robots:
            return [f"{prefix}: require_jack_down set but no jack robots configured"]
        states = {r: self.jack_state_fn(r) for r in self.jack_robots}
        if any(st == '0' for st in states.values()):
            return []
        shown = ', '.join(f"{r}={st if st is not None else 'NO_SERVER'}" for r, st in states.items())
        return [f"{prefix}: no jack DOWN and ready ({shown}) - fix with jack_ctl.py / jack_server"]

    def errors_for(self, desc, stage):
        """Return a list of reasons this fleet cannot do the pickup/dropoff (empty = OK)."""
        errors = []
        prefix = f"[{self.fleet_name}] {stage}"

        handler = desc.get('handler', '')
        if self.accepted_handlers and handler not in self.accepted_handlers:
            errors.append(f"{prefix}: handler '{handler}' not served by this fleet "
                          f"(accepted: {sorted(self.accepted_handlers)})")

        payload = desc.get('payload', [])
        components = [payload] if isinstance(payload, dict) else list(payload or [])
        if not components:
            errors.append(f"{prefix}: empty payload")

        total_items = 0
        total_kg = 0.0
        for c in components:
            sku = str(c.get('sku', ''))
            qty = int(c.get('quantity', 0))
            total_items += qty
            if self.accepted_skus and sku not in self.accepted_skus:
                errors.append(f"{prefix}: sku '{sku}' not handled by {self.mechanism} "
                              f"(accepted: {sorted(self.accepted_skus)})")
                continue
            if sku not in self.catalogue:
                errors.append(f"{prefix}: sku '{sku}' has no weight in sku_catalogue")
                continue
            total_kg += self.catalogue[sku] * qty

        if total_items > self.max_items:
            errors.append(f"{prefix}: {total_items} items > max_items {self.max_items}")
        if total_kg > self.max_load_kg:
            errors.append(f"{prefix}: load {total_kg:.2f} kg > max_load_kg {self.max_load_kg}")
        if stage == 'pickup':
            errors += self.jack_errors(prefix)
        return errors

    def make_callback(self, stage, logger):
        """Build the consider callback RMF calls with the pickup/dropoff json (a dict)."""
        def check(desc):
            confirm = rmf_adapter.fleet_update_handle.Confirmation()
            errors = self.errors_for(desc, stage)
            if errors:
                confirm.set_errors(errors)
                for e in errors:
                    logger.warn(f"Not bidding: {e}")
            else:
                confirm.accept()
                logger.info(f"[{self.fleet_name}] {stage} accepted: "
                            f"place={desc.get('place')} handler={desc.get('handler', '')} "
                            f"payload={desc.get('payload')}")
            return confirm
        return check
