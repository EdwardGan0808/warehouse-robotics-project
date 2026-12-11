"""
@date : 2018-07
@author : {xiaoyu.ge, xiao.tian}@dorabot.com
@brief : Vechile's queuing system
"""
from pygame import Rect
from geometry import Point
from collections import deque
class SimpleQueue:
    """ This class implements a simple queuing system with a single lane
    Attributes:
    agent_slot_map -- a hash map: agent_id ---> assigned_slot
    """
    def __init__(self, region):
        # Create rectangle region
        self.region = region
        # Discretise the space into grids
        self.length = 0
        self.agents= []
        self.agent_slot_map = {}
        self.__setup_slots()

    def num_agents(self):
        return len(self.agents)

    def enter(self,agent):

        # A repeated request must not create another membership for the same ID.
        for index, member in enumerate(self.agents):
            if member.id == agent.id:
                return index
        if len(self.agents) >= len(self.slots):
            raise OverflowError("Port queue has no free slots")
        self.agents.append(agent)
        self.length = len(self.agents)
        self.__arrange_slots()
        return self.length-1

    def exits(self, agent):
        # Distance-based reordering can move an EXITING agent away from index 0.
        index = next((i for i, member in enumerate(self.agents)
                      if member.id == agent.id), None)
        if index is None:
            raise KeyError("Agent {} is not in this port queue".format(agent.id))
        self.agents.pop(index)
        self.length = len(self.agents)
        self.__arrange_slots()
        return

    def get_slot(self, agent):
        """ All Agents will be sorted each time an agent enters or exists from the queue
        """
        return self.agent_slot_map[agent.id]
    
    def __setup_slots(self):

        slot_side_length = 1
        num_of_slots = int(self.region.width/slot_side_length) + 1
        self.min_dist_to_port = 1
        y = self.region.y + self.region.height/2
        x = self.region.x 
        self.slots = [Point(x + i * slot_side_length, y) for i in range(num_of_slots)]
        
    def __arrange_slots(self, slots_reverse = False):
        self.agents.sort(reverse = slots_reverse, key = lambda agent: agent.position.distance(self.slots[0]))
        # try:
        #     self.self.agent[2::] = sorted(self.agent[2::],reverse = slots_reverse, key = lambda agent: agent.position.distance(self.slots[0]))
        # except:
        #     self.agents.sort(reverse = slots_reverse, key = lambda agent: agent.position.distance(self.slots[0]))
        assert len(self.agents) <= len(self.slots)
        self.agent_slot_map.clear()
        for i, agent in enumerate(self.agents):
            self.agent_slot_map[agent.id] = self.slots[i]
