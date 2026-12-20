# Shared interactive Bash startup for the two Terminator layouts.
source ~/.bashrc

# Keep the suggested command editable and leave a normal shell after it finishes.
prompt_command() {
    local line
    if read -e -r -p '$ ' -i "$1" line && [[ -n $line ]]; then
        history -s "$line"
        eval "$line"
    fi
}

case "$FRANKA_PANE" in
    arm|gripper)
        args="config/charmander.yml"
        [[ $FRANKA_PANE == arm ]] && args+=" --eval"
        # Keep Bash on the NUC after the controller exits, with Up ready to retry.
        controller="./auto_scripts/auto_${FRANKA_PANE}.sh $args"
        remote="bash --rcfile <(printf '%s\n' 'source ~/.bashrc' 'cd ~/deoxys_control/deoxys || exit' 'history -s $controller' '$controller') -i"
        history -s "$(printf 'ssh -t %q %q' "jeremiah@$FRANKA_NUC" "$remote")"
        ssh -t "jeremiah@$FRANKA_NUC" "$remote"
        return
        ;;
esac

conda activate openteach || return
case "$FRANKA_PANE" in
    shell)
        cd ~/openteach ;;
    collect)
        cd ~/openteach && prompt_command 'bash collect_demo.bash asdf' ;;
    8080|8081)
        cd ~/lerobot && python -m lerobot.async_inference.policy_server --port "$FRANKA_PANE" ;;
    rollouts)
        cd ~/lerobot && prompt_command 'bash auto_rollouts_stackFour.bash ' ;;
    joints)
        cd ~/deoxys_control/deoxys/examples && prompt_command 'python reset_robot_joints.py --side --eval' ;;
    reset_gripper)
        cd ~/openteach && prompt_command 'python reset_gripper.py' ;;
    camera)
        cd ~/openteach && python robot_camera.py ;;
    errors)
        cd ~/openteach && python ~/deoxys_control/deoxys/auto_scripts/read_franka_errors.py ;;
esac
