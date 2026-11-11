package com.team4198.lib.subsystems;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

public class SimpleMotorSubsystemConstants {

    public record FollowerConfig(Motor motor, boolean inverted) {}

    private final String name;

    private Motor leader;

    private final List<FollowerConfig> followers = new ArrayList<>();

    public SimpleMotorSubsystemConstants(String name) {
        this.name = name;
    }

    /**
     * @return The name of the subsystem
     */
    public String getName() {
        return name;
    }

    /**
     * @param motor - the leader motor of the config
     */
    public void setLeader(Motor motor) {
        leader = motor;
    }

    /**
     * @param follower - a follower motor to add to follow the leader
     */
    public void addFollower(Motor follower) {
        addFollower(follower, false);
    }

    /**
     * @param follower - a follower motor to add to follow the leader
     * @param inverted - whether or not the follower is inverted compared to the leader
     */
    public void addFollower(Motor follower, boolean inverted) {
        if (leader == null) {
            throw new IllegalArgumentException(
                "Must have a leader motor before you add a follower motor"
            );
        }
        followers.add(new FollowerConfig(follower, inverted));
    }

    /**
     * @return The leader motor
     */
    public Motor getLeader() {
        return leader;
    }

    /**
     * @param index - index of the follower
     * @return The follower motor at the specified index
     */
    public Motor getFollower(int index) {
        if (index < 0 || index >= followers.size()) {
            throw new IllegalArgumentException("Index is out of bounds");
        }
        return followers.get(index).motor();
    }

    /**
     * @return The list of follower motors in this config
     */
    public List<FollowerConfig> getFollowers() {
        return Collections.unmodifiableList(followers);
    }
}