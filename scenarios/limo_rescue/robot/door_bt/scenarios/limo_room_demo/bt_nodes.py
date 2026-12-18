from subprocess import SubprocessError

from modules.base_bt_nodes import Node, Sequence, Status


class BTNodeList:
    CONTROL_NODES = ['Sequence']
    ACTION_NODES = ['Step']
    CONDITION_NODES = []
    DECORATOR_NODES = []


class Step(Node):
    def __init__(self, name, agent, op):
        super().__init__(op)
        self.type = 'Action'

    async def run(self, agent, blackboard):
        feed = getattr(agent, 'display', None)
        if feed is not None:
            feed.mark(self.name, 'running')
            if feed.data['preview']:
                import asyncio
                await asyncio.sleep(2.5)
        print(f'▶ {self.name}', flush=True)
        try:
            getattr(agent, self.name)()
        except (RuntimeError, OSError, ValueError, EOFError, SubprocessError) as exc:
            print(f'중단 [{self.name}] {exc}', flush=True)
            self.status = Status.FAILURE
        else:
            self.status = Status.SUCCESS
        if feed is not None:
            feed.mark(self.name, self.status.name.lower())
        return self.status
