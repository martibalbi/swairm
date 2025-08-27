# built-in
import random
import math
import logging
# third-party
import matplotlib.pyplot as plt
# local
from Node import Node
import Defines as defines

class Robot(Node):
    def __init__(self, node_id, x, y):
        super().__init__(node_id, x, y, rank=float('inf'), parent_id=0)
        # Motion state
        self.heading = random.uniform(0, 2 * math.pi)  # Random initial heading
        self.speed = 0.2 # Speed in m/s
        
    #======================== public ==========================================
    # Movement methods
    def move(self, new_x, new_y):
        """Moves the robot to a new position."""
        self.x = new_x
        self.y = new_y

    def move_straight_with_random_turn(self, field_length, field_width, robots, p_turn=0.05, speed=None, min_dist=2.0):
        """
        Move in a straight line using persistent heading.
        At each interval, with probability p_turn, pick a new random heading.
        Bounce off walls and steer away from robots if too close.
        """
        dt = defines.SCHEDULER_INTERVAL / 1000  # Convert ASNs to seconds
        v = self.speed if speed is None else speed  # Speed in m/s

        # Maybe change direction
        if random.random() < p_turn:
            self.heading = random.uniform(0, 2 * math.pi)  # New random heading

        # Propose straight step
        step = v * dt
        cos_h = math.cos(self.heading)
        sin_h = math.sin(self.heading)
        new_x = self.x + step * cos_h
        new_y = self.y + step * sin_h

        # Wall bounce: reflect heading when crossing boundaries
        bounced = False
        if new_x < 0:
            new_x = -new_x
            self.heading = math.pi - self.heading
            bounced = True
        elif new_x > field_length:
            new_x = 2*field_length - new_x
            self.heading = math.pi - self.heading
            bounced = True

        if new_y < 0:
            new_y = -new_y
            self.heading = -self.heading
            bounced = True
        elif new_y > field_width:
            new_y = 2*field_width - new_y
            self.heading = -self.heading
            bounced = True

        # Normalize heading
        self.heading = (self.heading + 2*math.pi) % (2*math.pi)

        # Robot avoidance: if too close to another robot at proposed new position, steer away
        # We’ll compute a repulsion vector and adjust the heading slightly.
        repel_x, repel_y = 0.0, 0.0
        for other in robots:
            if other.node_id == self.node_id:
                continue
            dx = new_x - other.x
            dy = new_y - other.y
            dist = math.hypot(dx, dy)
            if dist < min_dist and dist > 1e-6:
                # Repulsion strength increases as distance shrinks
                strength = (min_dist - dist) / min_dist
                repel_x += (dx / dist) * strength
                repel_y += (dy / dist) * strength
        
        if repel_x != 0.0 or repel_y != 0.0:
            # Blend current heading with repulsion vector to steer away
            repel_angle = math.atan2(repel_y, repel_x)
            # Turn partially toward repel direction to avoid sharp jitter
            blend = 0.6 # turn strength 0..1
            # Interpolate angles (simple approach via vectors)
            dir_x = math.cos(self.heading)
            dir_y = math.sin(self.heading)
            blend_x = (1 - blend) * dir_x + blend * math.cos(repel_angle)
            blend_y = (1 - blend) * dir_y + blend * math.sin(repel_angle)
            if blend_x != 0.0 or blend_y != 0.0:
                self.heading = math.atan2(blend_y, blend_x)
                # Recompute new_x, new_y based on adjusted heading
                new_x = self.x + step * math.cos(self.heading)
                new_y = self.y + step * math.sin(self.heading)
                # Clamp to field boundaries
                new_x = min(max(new_x, 0), field_length)
                new_y = min(max(new_y, 0), field_width)

        # Move
        self.move(new_x, new_y)
        
        return True

    def move_random_direction(self, field_length, field_width, robots, speed=0.2, min_dist=2.0, wall_margin=1.0, max_attempts=20):
        """
        Move in a random direction, occasionally taking a longer step (Levy flight style),
        while avoiding overlap and bouncing off walls if too close.
        """
        for _ in range(max_attempts):
            # With 20% probability, take a long step (up to 5x speed)
            if random.random() < 0.2:
                step = speed * defines.SCHEDULER_INTERVAL/1000 * random.uniform(3, 5)
            else:
                step = speed * defines.SCHEDULER_INTERVAL/1000 # Speed in m/s but we move it every 250 ms

            angle = random.uniform(0, 2 * math.pi)

            # Wall avoidance: if near a wall, bias direction away
            if self.x < wall_margin and math.cos(angle) < 0:
                angle = random.uniform(-math.pi/2, math.pi/2)
            if self.x > field_length - wall_margin and math.cos(angle) > 0:
                angle = random.uniform(math.pi/2, 3*math.pi/2)
            if self.y < wall_margin and math.sin(angle) < 0:
                angle = random.uniform(0, math.pi)
            if self.y > field_width - wall_margin and math.sin(angle) > 0:
                angle = random.choice([random.uniform(-math.pi, -math.pi/2), random.uniform(math.pi/2, math.pi)])

            new_x = self.x + step * math.cos(angle)
            new_y = self.y + step * math.sin(angle)

            # Clamp to field boundaries
            new_x = min(max(new_x, 0), field_length)
            new_y = min(max(new_y, 0), field_width)

            # Check for overlap
            overlap = False
            for other in robots:
                if other.node_id != self.node_id:
                    dist = math.hypot(new_x - other.x, new_y - other.y)
                    if dist < min_dist:
                        overlap = True
                        # Push away from the overlapping robot
                        if dist == 0:
                            push_angle = random.uniform(0, 2*math.pi)
                            dx = math.cos(push_angle)
                            dy = math.sin(push_angle)
                        else:
                            dx = (new_x - other.x) / dist
                            dy = (new_y - other.y) / dist
                        push_dist = min_dist - dist
                        new_x += dx * push_dist
                        new_y += dy * push_dist
                        # Clamp again to field boundaries
                        new_x = min(max(new_x, 0), field_length)
                        new_y = min(max(new_y, 0), field_width)
                        break
            if not overlap:
                self.move(new_x, new_y)
                return True
        # If no valid move found after max_attempts, stay in place
        return False

    # Traffic methods
    def generate_packet(self, asn):
        """Creates a packet and adds it to the queue."""
        # If the queue is full, drop eldest packets
        while len(self.queue) >= defines.MAX_QUEUE_LENGTH:
            self.queue.pop(0)  # Drop the oldest packet
            self.num_packets_lost_queue += 1

        packet = {
            'type': 'data',
            'sender_id': self.node_id,
            'asn': asn,
        }
        self.queue.append(packet)
        self.traffic_stats['count'] += 1

    #======================== private ==========================================
    # Other methods
    def __repr__(self):
        return f"Robot {self.node_id}: pos=({self.x:.1f},{self.y:.1f}), queue={self.get_queue_size()}, parent={self.parent_id}"