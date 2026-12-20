#include "rl_control/RL_LQR_control_node.hpp"

/* Constructor */
RLLQRController::RLLQRController(/* args */): 
priv_handle("~"), dist(0.0, 0.2)
{
    ROS_DEBUG("Constructor called.");

    state_x = Eigen::VectorXd::Zero(2);
    state_y = Eigen::VectorXd::Zero(2);
    old_state_x = Eigen::VectorXd::Zero(2);
    old_state_y = Eigen::VectorXd::Zero(2);

    augmented_state_x = Eigen::VectorXd::Zero(3);
    augmented_state_y = Eigen::VectorXd::Zero(3);
    old_augmented_state_x = Eigen::VectorXd::Zero(3);
    old_augmented_state_y = Eigen::VectorXd::Zero(3);

    //TODO: find a better way to choose the vector size
    bar_x = Eigen::VectorXd::Zero(6);
    bar_x = Eigen::VectorXd::Zero(6);
    theta = Eigen::VectorXd::Zero(6);

    theta << 55.3444, 20.9276, 1.0136, 38.5627, 0.9893, 1.0418;

    Kx = Eigen::RowVectorXd::Zero(2);
    Ky = Eigen::RowVectorXd::Zero(2);
    kz = Eigen::RowVectorXd::Zero(2);

    K0factor = 1.0/20.0;
    THETA0factor = 0.4;
    PRLS0factor=10e3;
    Kx << 0.4880, 0.5139;
    Ky <<  0.4880, 0.5139;
    kz << 0, 0;

    //initial gain
    Kx = Kx * K0factor; 
    Ky = Ky * K0factor;

    ROS_INFO_STREAM("Initial Kx" << Kx);

    theta = theta * THETA0factor;

    countk = 0;

    prls = Eigen::MatrixXd::Identity(theta.size(),theta.size()) * PRLS0factor;
    ROS_INFO_STREAM("PRLS0factor" << PRLS0factor);
}

/* Destructor */
RLLQRController::~RLLQRController()
{
}

void RLLQRController::configNode(){
    configSubscribers();
    configPublishers();
}

void RLLQRController::configSubscribers(){
    curPosSub = handle.subscribe("/dji_sdk/local_position", 1, &RLLQRController::receivePos, this);
    curVelSub = handle.subscribe("/dji_sdk/velocity", 1, &RLLQRController::receiveVel, this);
}

void RLLQRController::configPublishers(){
    vel_pub = handle.advertise<sensor_msgs::Joy>("/dji_sdk/flight_control_setpoint_generic", 1);
    reward_pub = handle.advertise<std_msgs::Float64>("/rl_control/reward", 1);

}

void RLLQRController::receivePos(const geometry_msgs::PointStamped::ConstPtr& msg){
    if (msg){
        cur_pos.x() = msg->point.x; 
        cur_pos.y() = msg->point.y; 
        cur_pos.z() = msg->point.z;

        flag_pos = true;
    }
}

void RLLQRController::receiveVel(const geometry_msgs::Vector3Stamped::ConstPtr& msg){
    if (msg)
    {
        cur_vel.x() = msg->vector.x;
        cur_vel.y() = msg->vector.y;
        cur_vel.z() = msg->vector.z;

        flag_vel = true;
    }
}

Eigen::VectorXd RLLQRController::fromx2xbar(const Eigen::VectorXd& x)
{
    int n = x.size();

    int m = n + (n* (n-1))/2;
    Eigen::VectorXd xbar(m);
    
    int k = 0;

    for (int i = 0; i < n; i++) 
    {
        xbar(k++) = x(i) * x(i);
    }

    for (int i = 0; i < n - 1; i++) {
        for (int j = i + 1; j < n; j++) 
        {
            xbar(k++) = x(i) * x(j);
        }
    }

    return -xbar;
}

Eigen::MatrixXd RLLQRController::FromTHETAtoP(const Eigen::VectorXd& theta, int sizeOfAugState)
{

    int N = (sizeOfAugState * (sizeOfAugState + 1))/2;

    Eigen::MatrixXd indx(N, 2);

    int count = 0;

    for (int i = 0; i < sizeOfAugState; i++)
    {
        indx(count, 0) = i;
        indx(count, 1) = i; 
        count++;
    }
  
    for(int i = 0; i < sizeOfAugState; i++)
    {
        for(int j = i+1; j < sizeOfAugState; j++)
        {   
            indx(count, 0) = i;
            indx(count, 1) = j; 
            count++;
        }
    }


    Eigen::MatrixXd Pout1, Pout2, Pout;

    Pout1 = Eigen::MatrixXd::Zero(sizeOfAugState, sizeOfAugState);
    Pout2 = Eigen::MatrixXd::Zero(sizeOfAugState, sizeOfAugState);
    Pout  = Eigen::MatrixXd::Zero(sizeOfAugState, sizeOfAugState);
    int k = 0;

    for (int i = 0; i < sizeOfAugState; i++)
    {
        Pout1(indx(i, 0), indx(i, 1)) = theta(k);
        k++;
    }


    for (int i = sizeOfAugState; i < N; i++)
    {
        Pout2(indx(i, 0), indx(i, 1)) = theta(k)/2;
        k++;
    }

    Pout = Pout1 + Pout2 + Pout2.transpose();

    return Pout; 
}

void RLLQRController::UpdateRLS(Eigen::VectorXd& theta, std::vector<Eigen::VectorXd>& phi, Eigen::Vector3d& Erls, Eigen::MatrixXd& prls, double& mu)
{
    
    double phiT_P_phi = phi[0].transpose() * prls * phi[0];
    if (phiT_P_phi > 1e-6) // evita divisões por zero ou muito pequenas
    {
        theta = theta + (prls * phi[0] * Erls.x()) / (mu + phiT_P_phi);
        prls = (1.0/mu) * prls - (1.0/mu) * (prls * phi[0] * phi[0].transpose() * prls) / (mu + phiT_P_phi);
    }
}

void RLLQRController::UpdateGain(Eigen::VectorXd& theta)
{
    // Recovering H from theta
    int z = augmented_state_x.size();

    H.resize(3);
    H[0] = FromTHETAtoP(theta, z);

    Eigen::FullPivLU<Eigen::MatrixXd> lu_decomp(H[0]);
    int rank = lu_decomp.rank();
    
    if (rank == z)
    {
        // Update Gain
        //TODO: is there a better way to do that?
        double inv_scalar = 1.0 / H[0](z-1, z-1);

        switch(gain_update)
        {
            case 1:
                Kx = inv_scalar*H[0].row(z-1).segment(0,z-1);
                ROS_INFO_STREAM("Updated Kx: " << Kx);
                break;
            default:
                Eigen::RowVectorXd Kxx;
                Kxx = inv_scalar*H[0].row(z-1).segment(0,z-1);
                ROS_INFO_STREAM("Updated Kxx: " << Kxx);
                break;
        }

        countk = 1;
    }
    else
    {
        ROS_INFO_STREAM("rank ruim" << rank);            
    }
}

Eigen::Vector3d RLLQRController::Excitation(double& t)
{
    // white noise
    Eigen::Vector3d noise_white, noise_sin, excitation;

    noise_white.x() = dist(generator);

    // sinuidal noise

    noise_sin.x() =   0.5 * sin(2*M_PI*0.5*t)
                    + 0.4 * sin(2*M_PI*2.0*t)
                    + 0.3 * sin(2*M_PI*5.0*t)
                    + 0.2 * sin(2*M_PI*7.0*t);

    
    // ROS_INFO_STREAM("excitation" << excitation);
    return excitation = noise_white + noise_sin;
}



void RLLQRController::sendCmdVel(double h){

    if (flag_pos && flag_vel)
    {
        double Q=1, R=1, gamma = 0.5, mu = 1.0;
        static double t = 0.0;
        t += h;

        if (flag_first_pos)
        {
            old_pos = cur_pos;
            flag_first_pos = false;
        }

        if (flag_first_vel)
        {
            old_vel = cur_vel;
            flag_first_vel = false;
        }

        old_state_x << old_pos.x(), old_vel.x();
        old_state_y << old_pos.y(), old_vel.y();

        old_u.x() = - Kx * old_state_x;
        old_u.y() = - Ky * old_state_y;

        old_augmented_state_x << old_state_x, old_u.x();
        old_augmented_state_y << old_state_y, old_u.y();


        Eigen::VectorXd old_bar_x(theta.size());

        old_bar_x = fromx2xbar(old_augmented_state_x);

        state_x << cur_pos.x(), cur_vel.x();
        state_y << cur_pos.y(), cur_vel.y();

        excitation = Excitation(t);

        u.x() = - Kx * state_x + excitation.x();
        // u.y() = - Ky * state_y + excitation.y();
        u.y() = 0.0;
        u.z() = 0.0;

        vel_msg.header.stamp = ros::Time::now();
        vel_msg.header.frame_id = "ground_ENU";
        vel_msg.axes = {u.x(), u.y(), u.z(), 0.0f, 73};

        vel_pub.publish(vel_msg);

        augmented_state_x << state_x, u.x();
        augmented_state_y << state_x, u.y();

        Eigen::VectorXd bar_x(theta.size());
        bar_x = fromx2xbar(augmented_state_x);
        
        phi.resize(3);

        phi[0] = old_bar_x - gamma * bar_x;


        //REWARD

        reward.x() = - state_x.transpose() * Q * state_x - u.x() * R * u.x();

        std_msgs::Float64 msg;
        msg.data = reward.x();
        reward_pub.publish(msg);


        //error

        Erls.x() = reward.x() - phi[0].transpose() * theta;
        // ROS_INFO_STREAM("erls" << Erls); 


       
        // RLS
        UpdateRLS(theta, phi, Erls, prls, mu);
        ROS_INFO_STREAM("theta" << theta); 


        if (countk > 50)
        {
            UpdateGain(theta);
        }

        // Update old pos
        old_pos = cur_pos;

        //Update old vel
        old_vel = cur_vel;

        countk++;

    }

}

int main(int argc, char **argv){

    ros::init(argc, argv, "RL_LQR_control_node");
    ROS_INFO("This node has started.");
    RLLQRController nh;

    nh.configNode();

    ros::Time start_time = ros::Time::now();

    ros::Rate sampling_rate(50);    // Hertz
    while(ros::ok()){

        // ros::Time current_time = ros::Time::now();

        // double h = (current_time - start_time).toSec();
        double h = 1.0/50.0;
        ros::spinOnce();
        nh.sendCmdVel(h);

        sampling_rate.sleep();
    }
}
