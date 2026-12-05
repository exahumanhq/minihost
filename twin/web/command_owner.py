# Copied unchanged from the robot's Host code so mock_host.py can enforce the same
# one-sender rule without the whole LeRobot tree:
#   github.com/Ben369369/Exahuman, src/lerobot/robots/alohamini/command_owner.py
#   (the lerobot_alohamini import, Apache-2.0, licence text in twin/LICENSE).
# If the Host's copy changes, copy it here again.
"""Single-writer command ownership, released only after the Host watchdog stops motion."""

from collections import OrderedDict


class CommandOwner:
    def __init__(self) -> None:
        self.owner: str | None = None
        self.epoch = 0
        self._sequences: OrderedDict[str, int] = OrderedDict()

    def accept(self, metadata: dict, host_session_id: str) -> bool:
        client = metadata.get("client_id", "legacy")
        if metadata and (
            type(metadata.get("control_epoch")) is not int
            or metadata["control_epoch"] != self.epoch
            or metadata.get("host_session_id") != host_session_id
        ):
            return False
        if metadata.get("host_session_id", host_session_id) != host_session_id:
            return False
        if self.owner is not None and self.owner != client:
            return False
        if metadata:
            sequence = metadata["sequence"]
            if sequence <= self._sequences.get(client, -1):
                return False
            self._sequences[client] = sequence
            self._sequences.move_to_end(client)
            if len(self._sequences) > 256:
                self._sequences.popitem(last=False)
        self.owner = client
        return True

    def release(self) -> None:
        self.owner = None
        self.epoch += 1
