#ifndef NEURAL_NETWORK_H
#define NEURAL_NETWORK_H

#include <vector>
#include <functional>
#include <random>
#include <cmath>

class NeuralNetwork {
public:
    NeuralNetwork(const std::vector<int>& topology);
    ~NeuralNetwork();
    
    // İleri yayılım (forward propagation)
    std::vector<float> feedForward(const std::vector<float>& input);
    
    // Geri yayılım (backpropagation) - eğitim için
    void backPropagate(const std::vector<float>& target, float learningRate = 0.1f);
    
    // Ağırlıkları rastgele başlat
    void randomizeWeights();
    
    // Aktivasyon fonksiyonları
    static float sigmoid(float x);
    static float sigmoidDerivative(float x);
    static float relu(float x);
    static float reluDerivative(float x);
    static float tanhActivation(float x);
    static float tanhDerivative(float x);
    
    // Aktivasyon fonksiyonu seçimi
    void setActivationFunction(std::function<float(float)> func,
                               std::function<float(float)> deriv);
    
    // Ağırlıkları al/ayarla
    std::vector<std::vector<std::vector<float>>> getWeights() const;
    void setWeights(const std::vector<std::vector<std::vector<float>>>& weights);
    
    // Hata hesaplama
    float calculateError(const std::vector<float>& target, 
                        const std::vector<float>& output) const;
    
private:
    std::vector<int> topology_;
    std::vector<std::vector<float>> neurons_;
    std::vector<std::vector<std::vector<float>>> weights_;
    std::vector<std::vector<float>> biases_;
    std::vector<std::vector<float>> activations_;
    std::vector<std::vector<float>> errors_;
    
    std::function<float(float)> activationFunc_;
    std::function<float(float)> activationDeriv_;
    
    std::mt19937 rng_;
    
    void initializeNetwork();
    float randomWeight();
};

#endif // NEURAL_NETWORK_H

