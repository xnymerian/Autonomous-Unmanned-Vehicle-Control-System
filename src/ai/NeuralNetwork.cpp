#include "ai/NeuralNetwork.h"
#include <algorithm>
#include <numeric>

NeuralNetwork::NeuralNetwork(const std::vector<int>& topology)
    : topology_(topology), rng_(std::random_device{}()) {
    activationFunc_ = sigmoid;
    activationDeriv_ = sigmoidDerivative;
    initializeNetwork();
}

NeuralNetwork::~NeuralNetwork() {
}

void NeuralNetwork::initializeNetwork() {
    // Nöron katmanlarını oluştur
    neurons_.resize(topology_.size());
    activations_.resize(topology_.size());
    errors_.resize(topology_.size());
    
    for (size_t i = 0; i < topology_.size(); ++i) {
        neurons_[i].resize(topology_[i], 0.0f);
        activations_[i].resize(topology_[i], 0.0f);
        errors_[i].resize(topology_[i], 0.0f);
    }
    
    // Ağırlıkları ve bias'ları oluştur
    weights_.resize(topology_.size() - 1);
    biases_.resize(topology_.size() - 1);
    
    for (size_t i = 0; i < weights_.size(); ++i) {
        weights_[i].resize(topology_[i + 1]);
        biases_[i].resize(topology_[i + 1], 0.0f);
        
        for (int j = 0; j < topology_[i + 1]; ++j) {
            weights_[i][j].resize(topology_[i]);
            for (int k = 0; k < topology_[i]; ++k) {
                weights_[i][j][k] = randomWeight();
            }
            biases_[i][j] = randomWeight();
        }
    }
}

std::vector<float> NeuralNetwork::feedForward(const std::vector<float>& input) {
    if (input.size() != static_cast<size_t>(topology_[0])) {
        return {};
    }
    
    // Giriş katmanını ayarla
    for (size_t i = 0; i < input.size(); ++i) {
        neurons_[0][i] = input[i];
        activations_[0][i] = input[i];
    }
    
    // İleri yayılım
    for (size_t layer = 0; layer < weights_.size(); ++layer) {
        for (int neuron = 0; neuron < topology_[layer + 1]; ++neuron) {
            float sum = biases_[layer][neuron];
            
            for (int prevNeuron = 0; prevNeuron < topology_[layer]; ++prevNeuron) {
                sum += activations_[layer][prevNeuron] * 
                       weights_[layer][neuron][prevNeuron];
            }
            
            neurons_[layer + 1][neuron] = sum;
            activations_[layer + 1][neuron] = activationFunc_(sum);
        }
    }
    
    // Çıkış katmanını döndür
    return activations_.back();
}

void NeuralNetwork::backPropagate(const std::vector<float>& target, float learningRate) {
    if (target.size() != static_cast<size_t>(topology_.back())) {
        return;
    }
    
    // Çıkış katmanı hatalarını hesapla
    size_t outputLayer = topology_.size() - 1;
    for (size_t i = 0; i < target.size(); ++i) {
        float output = activations_[outputLayer][i];
        errors_[outputLayer][i] = (target[i] - output) * 
                                  activationDeriv_(neurons_[outputLayer][i]);
    }
    
    // Geri yayılım: gizli katmanlar için hata hesapla
    for (int layer = static_cast<int>(outputLayer) - 1; layer > 0; --layer) {
        for (int neuron = 0; neuron < topology_[layer]; ++neuron) {
            float error = 0.0f;
            for (int nextNeuron = 0; nextNeuron < topology_[layer + 1]; ++nextNeuron) {
                error += errors_[layer + 1][nextNeuron] * 
                        weights_[layer][nextNeuron][neuron];
            }
            errors_[layer][neuron] = error * 
                                    activationDeriv_(neurons_[layer][neuron]);
        }
    }
    
    // Ağırlıkları güncelle
    for (size_t layer = 0; layer < weights_.size(); ++layer) {
        for (int neuron = 0; neuron < topology_[layer + 1]; ++neuron) {
            // Bias güncelle
            biases_[layer][neuron] += learningRate * errors_[layer + 1][neuron];
            
            // Ağırlık güncelle
            for (int prevNeuron = 0; prevNeuron < topology_[layer]; ++prevNeuron) {
                weights_[layer][neuron][prevNeuron] += 
                    learningRate * errors_[layer + 1][neuron] * 
                    activations_[layer][prevNeuron];
            }
        }
    }
}

void NeuralNetwork::randomizeWeights() {
    for (size_t i = 0; i < weights_.size(); ++i) {
        for (size_t j = 0; j < weights_[i].size(); ++j) {
            for (size_t k = 0; k < weights_[i][j].size(); ++k) {
                weights_[i][j][k] = randomWeight();
            }
            biases_[i][j] = randomWeight();
        }
    }
}

float NeuralNetwork::sigmoid(float x) {
    return 1.0f / (1.0f + std::exp(-x));
}

float NeuralNetwork::sigmoidDerivative(float x) {
    float s = sigmoid(x);
    return s * (1.0f - s);
}

float NeuralNetwork::relu(float x) {
    return std::max(0.0f, x);
}

float NeuralNetwork::reluDerivative(float x) {
    return x > 0.0f ? 1.0f : 0.0f;
}

float NeuralNetwork::tanhActivation(float x) {
    return std::tanh(x);
}

float NeuralNetwork::tanhDerivative(float x) {
    float t = std::tanh(x);
    return 1.0f - t * t;
}

void NeuralNetwork::setActivationFunction(std::function<float(float)> func,
                                          std::function<float(float)> deriv) {
    activationFunc_ = func;
    activationDeriv_ = deriv;
}

std::vector<std::vector<std::vector<float>>> NeuralNetwork::getWeights() const {
    return weights_;
}

void NeuralNetwork::setWeights(const std::vector<std::vector<std::vector<float>>>& weights) {
    weights_ = weights;
}

float NeuralNetwork::calculateError(const std::vector<float>& target, 
                                    const std::vector<float>& output) const {
    if (target.size() != output.size()) {
        return 0.0f;
    }
    
    float error = 0.0f;
    for (size_t i = 0; i < target.size(); ++i) {
        float diff = target[i] - output[i];
        error += diff * diff;
    }
    return error / (2.0f * target.size());
}

float NeuralNetwork::randomWeight() {
    std::uniform_real_distribution<float> dist(-1.0f, 1.0f);
    return dist(rng_);
}

